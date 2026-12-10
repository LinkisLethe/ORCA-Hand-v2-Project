"""First-time movement is bounded without inventing completed calibration."""
from dataclasses import replace
import json
from pathlib import Path
from unittest.mock import Mock

import pytest

from orca_core.calibration import CalibrationResult
from orca_core.commissioning import CommissioningCaps, CommissioningSession, CommissioningWorker
from orca_core.commissioning import calibration_trial_bounds
from orca_core.hand_config import OrcaHandConfig
from orca_core.hardware_hand import OrcaHand
from orca_core.hardware.motor_factory import create_mock_motor_client
from orca_core.hardware.sts3215_client import RAD_PER_COUNT, STS3215Client
from orca_core.utils.timing import monotonic


@pytest.fixture
def hand(tmp_path):
    root = Path(__file__).resolve().parents[1]
    config = OrcaHandConfig.from_config_path(str(root / 'configs/sts3215-right/config.yaml'))
    config = replace(config, calibration_path=str(tmp_path / 'calibration.yaml'))
    hand = OrcaHand(config=config)
    client = create_mock_motor_client('sts3215', config.motor_ids, 'mock', 1_000_000)
    client.connect()
    for mid in client.motor_ids:
        client._pos[mid] = 2000 * RAD_PER_COUNT
        client._operating_mode[mid] = 1
    client._manual_sample_period = 1 / 60
    hand._motor_client = client
    yield hand
    client.disconnect()


def finish_step(trial):
    for _ in range(20):
        trial.tick()
        if trial.target is None:
            return
    pytest.fail("Velocity step did not stop")


def session(hand, **kwargs):
    return CommissioningSession(hand, 'index_pip', (1500, 3000), CommissioningCaps(), **kwargs)


def test_unmeasured_wrist_uses_fresh_position_instead_of_stale_trial(hand, recorded_settings):
    store = recorded_settings.with_name('commissioning_limits.json')
    store.write_text(json.dumps({'motors': {'1': {'joint': 'wrist', 'trial_counts': [0, 128]}}}))
    hand.motor_client._pos[1] = 190 * RAD_PER_COUNT
    bounds = calibration_trial_bounds(hand, 'wrist', recorded_settings, 190)
    assert bounds[0] <= 190 < bounds[1]
    assert bounds[1] - bounds[0] <= 2048
    trial = CommissioningSession(hand, 'wrist', bounds, CommissioningCaps(), True, recorded_settings)
    trial.endpoint_editing = True
    trial.prepare()
    trial.step(1)
    finish_step(trial)
    assert hand.motor_client._pos[1] / RAD_PER_COUNT == pytest.approx(201)
    trial.release()


def test_automatic_trial_never_replaces_recorded_endpoints_to_fit_current(hand, recorded_settings):
    assert calibration_trial_bounds(hand, 'index_pip', recorded_settings, 1000) == [1559, 3096]


def test_unknown_wrist_trial_respects_first_mark_and_half_turn(hand, recorded_settings):
    store = recorded_settings.with_name('commissioning_limits.json')
    store.write_text(json.dumps({'motors': {'1': {'joint': 'wrist', 'pending_endpoints': {
        'lower': {'position_counts': 190}}}}}))
    assert calibration_trial_bounds(hand, 'wrist', recorded_settings, 500) == [190, 2238]
    with pytest.raises(ValueError, match='conflicts with a saved endpoint'):
        calibration_trial_bounds(hand, 'wrist', recorded_settings, 100)


@pytest.fixture
def recorded_settings(tmp_path, hand):
    root = Path(__file__).resolve().parents[1]
    for name in ('vision_teleop.json', 'servo_debug.json', 'servo_limits.json'):
        (tmp_path / name).write_bytes((root / name).read_bytes())
    # This fixture has no saved motor poses. Pose-path tests explicitly install
    # their own operator-selected pair, independent of the workstation config.
    vision_path = tmp_path / 'vision_teleop.json'
    vision_config = json.loads(vision_path.read_text(encoding='utf-8'))
    vision_config.pop('thumb_root_hold', None)
    vision_config.pop('finger_pose_follow', None)
    vision_config.pop('thumb_follow_response', None)
    vision_config.pop('check_motion_direction', None)
    vision_config.pop('visual_position_limits_counts', None)
    # Workstation-specific straight references do not match this fixture's
    # original endpoint records. Tests for them install a matching reference.
    vision_config.pop('thumb_tip_straight', None)
    vision_path.write_text(json.dumps(vision_config), encoding='utf-8')
    # Existing bounded-motion cases use explicit non-wrapping direction records.
    from orca_core.commissioning import recorded_endpoints
    from orca_core.manual_limits import confirm_direction
    for joint, motor in hand.config.joint_to_motor_map.items():
        points = recorded_endpoints(hand, joint, tmp_path / 'vision_teleop.json')
        if points:
            confirm_direction(hand, motor, points, points['upper']['direction'])
    return tmp_path / 'vision_teleop.json'


def test_recorded_finger_limits_allow_bounded_steps_without_wrist_or_joint_mapping(hand, recorded_settings):
    trial = CommissioningSession(hand, 'index_pip', (1559, 3096), CommissioningCaps(), settings_path=recorded_settings)
    assert not hand.is_calibrated()
    assert trial.limits_saved and trial.limits_source == 'original_record'
    assert trial.soft_bounds == [1579, 3076]
    assert trial.endpoints['lower']['current_ma'] is None
    trial.prepare()
    trial.step(1)
    finish_step(trial)
    assert hand.motor_client._pos[2] / RAD_PER_COUNT == pytest.approx(2011)
    assert not hand.motor_client._torque_enabled[1]
    trial.capture('A', 10)
    assert trial.captures['A']['joint_angle_deg'] == 10
    assert not (recorded_settings.parent / 'commissioning_limits.json').exists()
    settings = json.loads(recorded_settings.read_text())
    assert settings['hardware']['confirmed'] is False
    assert settings['hardware']['legacy_limit_import']['coordinates_confirmed'] is False


def test_recorded_limits_enforce_margin_and_reject_changed_coordinates(hand, recorded_settings):
    trial = CommissioningSession(hand, 'index_pip', (1559, 3096), CommissioningCaps(), settings_path=recorded_settings)
    trial.prepare()
    hand.motor_client._pos[2] = 3075 * RAD_PER_COUNT
    with pytest.raises(ValueError, match='boundary'):
        trial.step(1)
    assert not any(hand.motor_client._torque_enabled.values())
    hand.motor_client._pos[2] = 1000 * RAD_PER_COUNT
    with pytest.raises(ValueError, match='1000.*1559.*3096'):
        trial.prepare()
    assert not any(hand.motor_client._torque_enabled.values())


def test_outside_recorded_limits_never_rewrites_mode_or_range(hand, recorded_settings):
    hand.motor_client._pos[7] = 4066 * RAD_PER_COUNT
    hand.motor_client.prepare_manual_velocity = Mock()
    trial = CommissioningSession(hand, 'ring_mcp', (817, 3293), CommissioningCaps(), True, recorded_settings)
    with pytest.raises(ValueError, match='current position 4066 is outside recorded limits 817..3293'):
        trial.prepare()
    hand.motor_client.prepare_manual_velocity.assert_not_called()
    assert not any(hand.motor_client._torque_enabled.values())


def test_verified_release_acknowledges_existing_fault_without_clearing_it(hand):
    trial = session(hand)
    client = hand.motor_client
    client._latch_load_fault(2, 'manual_worker_error', monotonic())
    assert not client.load_faults[2].torque_off_acknowledged
    trial.release()
    assert client.load_faults[2].torque_off_acknowledged
    assert client.load_faults[2].reason == 'manual_worker_error'
    with pytest.raises(ValueError, match='latched'):
        session(hand)
    CommissioningSession(hand, 'ring_pip', (1000, 3300), CommissioningCaps())


def test_release_write_ack_without_readback_does_not_unlock_other_motors(hand):
    client = hand.motor_client
    client._load_torque_is_off = Mock(return_value=False)
    client._latch_load_fault(2, 'manual_worker_error', monotonic())
    client._enforce_load_faults()
    assert not client.load_faults[2].torque_off_acknowledged
    with pytest.raises(ValueError, match='release unconfirmed'):
        CommissioningSession(hand, 'ring_pip', (1000, 3300), CommissioningCaps())


def test_unrecorded_wrist_and_revised_trial_still_require_endpoint_capture(hand, recorded_settings):
    for joint, bounds in (('wrist', (1900, 2100)), ('index_pip', (1500, 3200))):
        trial = CommissioningSession(hand, joint, bounds, CommissioningCaps(), settings_path=recorded_settings)
        assert not trial.limits_saved
        with pytest.raises(ValueError, match='maximum endpoints'):
            trial.capture('A', 10)


def record_limits(trial, hand):
    for side, count in (('lower', 1500), ('upper', 3000)):
        hand.motor_client._pos[2] = count * RAD_PER_COUNT
        trial.record_endpoint(side)
    trial.save_limits(35)
    hand.motor_client._pos[2] = 2000 * RAD_PER_COUNT


def test_first_calibration_needs_no_global_calibration_or_current_profile(hand):
    trial = session(hand)
    assert not hand.is_calibrated(verbose=False)
    assert not hand.motor_client.load_protection_configs
    trial.prepare()
    assert trial.ready
    assert not any(hand.motor_client._torque_enabled.values())


def test_velocity_step_zeros_speed_before_enable_and_never_writes_position_or_torque(hand):
    trial = session(hand)
    trial.prepare()
    client = hand.motor_client
    write, enable = client.write_manual_velocity, client.set_torque_enabled
    events = []
    client.write_manual_velocity = lambda mid, speed: (events.append(('speed', mid, speed)), write(mid, speed))[-1]
    client.set_torque_enabled = lambda ids, value, **kw: (events.append(('torque', ids, value)), enable(ids, value, **kw))[-1]
    client.write_desired_pos = Mock(side_effect=AssertionError('Position goal forbidden'))
    client.write_torque_limit = Mock(side_effect=AssertionError('Unrequested torque cap forbidden'))
    trial.step(1)
    assert events[:3] == [('speed', 2, 0), ('torque', [2], True), ('speed', 2, 60)]
    assert client._pos[2] / RAD_PER_COUNT == pytest.approx(2000)
    assert client._torque_limits[2] == 1000
    assert not any(value for mid, value in client._torque_enabled.items() if mid != 2)
    finish_step(trial)
    assert client._pos[2] / RAD_PER_COUNT == pytest.approx(2011)
    assert events[-2:] == [('speed', 2, 0), ('torque', [2], False)]
    client.write_desired_pos.assert_not_called()
    client.write_torque_limit.assert_not_called()


def test_boundary_rejects_step_without_torque_or_target(hand):
    trial = session(hand)
    hand.motor_client._pos[2] = 3000 * RAD_PER_COUNT
    trial.prepare()
    with pytest.raises(ValueError, match='boundary'):
        trial.step(1)
    assert not hand.motor_client._torque_enabled[2]
    assert hand.motor_client._pos[2] == 3000 * RAD_PER_COUNT


def test_current_trip_releases_and_locks_future_sessions(hand):
    trial = session(hand)
    trial.prepare()
    trial.step(1)
    hand.motor_client._cur[2] = 151
    with pytest.raises(RuntimeError, match='current_cutoff'):
        trial.tick()
    assert not hand.motor_client._torque_enabled[2]
    assert hand.motor_client.load_faults[2].torque_off_acknowledged
    with pytest.raises(ValueError, match='latched'):
        session(hand)


def test_timeout_trips_instead_of_repeating_or_holding(hand):
    trial = session(hand)
    trial.prepare()
    trial.step(1)
    hand.motor_client._pos[2] = 2000 * RAD_PER_COUNT
    trial.started = monotonic() - 2
    with pytest.raises(RuntimeError, match='timeout_or_stall'):
        trial.tick()
    assert not hand.motor_client._torque_enabled[2]


def test_stop_before_enable_prevents_motion(hand):
    trial = session(hand)
    trial.prepare()
    checks = iter([False, True])
    trial.step(1, lambda: next(checks))
    assert trial.target is None
    assert not any(hand.motor_client._torque_enabled.values())


def test_ui_heartbeat_loss_releases_and_latches(hand):
    worker = CommissioningWorker(session(hand))
    with worker._lock:
        worker._heartbeat = monotonic() - 1
    worker._thread.join(2)
    assert not worker._thread.is_alive()
    assert not worker.snapshot()[1]
    assert 'ui_timeout' in worker.snapshot()[0]
    assert not any(hand.motor_client._torque_enabled.values())
    worker.close()


@pytest.mark.parametrize('inverted', [False, True])
@pytest.mark.parametrize('counts', [(1800, 2300), (2300, 1800)])
def test_two_pose_mapping_round_trips_and_keeps_other_joints_uncalibrated(hand, inverted, counts):
    inversions = dict(hand.config.joint_inversion_dict, index_pip=inverted)
    hand.config = replace(hand.config, joint_inversion_dict=inversions)
    trial = session(hand)
    trial.prepare()
    record_limits(trial, hand)
    for slot, count, angle in zip(('A', 'B'), counts, (10, 80)):
        hand.motor_client._pos[2] = count * RAD_PER_COUNT
        trial.capture(slot, angle)
    trial.save()
    loaded = CalibrationResult.from_calibration_path(hand.config.calibration_path, hand.config.motor_ids)
    assert loaded.motor_limits_dict[1] == [None, None]
    assert not loaded.calibrated
    assert loaded.joint_roms_measured_dict['index_pip'] == [10, 80]
    for count, angle in zip(counts, (10, 80)):
        positions = hand._joint_to_motor_pos({'index_pip': angle})
        assert positions[1] / RAD_PER_COUNT == pytest.approx(count)
        hand.motor_client._pos[2] = count * RAD_PER_COUNT
        assert hand._motor_to_joint_pos(hand.get_motor_pos())['index_pip'] == pytest.approx(angle)
    log = Path(hand.config.calibration_path).with_name('commissioning_samples.jsonl')
    assert json.loads(log.read_text())['captures']['A']['position_counts'] == counts[0]


def test_wrist_trial_needs_explicit_half_turn_or_smaller_interval(hand):
    with pytest.raises(ValueError, match='half a turn'):
        CommissioningSession(hand, 'wrist', (0, 4095), CommissioningCaps())


def test_mode_change_requires_explicit_consent_and_leaves_torque_off(hand):
    hand.motor_client._operating_mode[2] = 0
    with pytest.raises(Exception, match='Allow velocity-mode'):
        session(hand).prepare()
    assert not hand.motor_client._torque_enabled[2]
    trial = session(hand, allow_mode_change=True)
    trial.prepare()
    assert hand.motor_client._operating_mode[2] == 1
    assert not hand.motor_client._torque_enabled[2]


def test_real_mode_setup_relocks_after_failed_mode_write():
    client = STS3215Client([2], 'unused')
    client.check_connected = Mock()
    client.set_torque_enabled = Mock(return_value=[])
    client._load_torque_is_off = Mock(return_value=True)
    registers = {33: 1, 55: 1}
    client._read_byte = lambda mid, address: registers[address]
    writes = []
    def write(mid, address, value):
        writes.append((address, value))
        if address == 33:
            return -1, 0
        registers[address] = value
        return 0, 0
    client.packet_handler.write1ByteTxRx = write
    with pytest.raises(Exception, match='readback failed'):
        client.prepare_commissioning_mode(2, True)
    assert writes == [(55, 0), (33, 0), (55, 1)]
    assert registers[55] == 1


def test_sram_verification_failure_never_enables_torque(hand):
    trial = session(hand)
    trial.prepare()
    hand.motor_client.verify_manual_velocity = Mock(side_effect=RuntimeError('Readback failed'))
    with pytest.raises(RuntimeError, match='Readback'):
        trial.step(1)
    assert not any(hand.motor_client._torque_enabled.values())


def test_failed_save_keeps_the_live_mapping_and_retains_sample_log(hand, monkeypatch):
    import orca_core.commissioning as commissioning
    trial = session(hand)
    trial.prepare()
    record_limits(trial, hand)
    for slot, count, angle in (('A', 1800, 10), ('B', 2300, 80)):
        hand.motor_client._pos[2] = count * RAD_PER_COUNT
        trial.capture(slot, angle)
    previous = hand.calibration
    monkeypatch.setattr(commissioning, 'persist_calibration', Mock(side_effect=OSError('Disk unavailable')))
    with pytest.raises(OSError, match='Disk unavailable'):
        trial.save()
    assert hand.calibration is previous
    assert not any(hand.motor_client._torque_enabled.values())
    assert Path(hand.config.calibration_path).with_name('commissioning_samples.jsonl').exists()


def test_invalid_feedback_aborts_before_enabling_torque(hand, monkeypatch):
    monkeypatch.setattr(hand.motor_client, 'read_commissioning_feedback', Mock(side_effect=OSError('No selected-motor reply')))
    with pytest.raises(RuntimeError, match='invalid_feedback'):
        session(hand).prepare()
    assert not any(hand.motor_client._torque_enabled.values())
    assert hand.motor_client.load_faults[2].torque_off_acknowledged


def test_real_mode_without_consent_never_unlocks_eeprom():
    client = STS3215Client([2], 'unused')
    client.check_connected = Mock()
    client.set_torque_enabled = Mock(return_value=[])
    client._load_torque_is_off = Mock(return_value=True)
    client._read_byte = Mock(return_value=1)
    client.packet_handler.write1ByteTxRx = Mock()
    with pytest.raises(Exception, match='Allow position-mode'):
        client.prepare_commissioning_mode(2, False)
    client.packet_handler.write1ByteTxRx.assert_not_called()


@pytest.mark.parametrize('consent', [False, True])
def test_real_mode_setup_repairs_zero_hardware_range_only_with_consent(consent):
    client = STS3215Client([1], 'unused')
    client.check_connected = Mock()
    client.set_torque_enabled = Mock(return_value=[])
    client._load_torque_is_off = Mock(return_value=True)
    registers = {9: 0, 11: 0, 33: 3, 55: 1}
    writes = []
    client._read_byte = lambda mid, address: registers[address]
    client.packet_handler.read2ByteTxRx = lambda mid, address: (registers[address], 0, 0)
    def write(mid, address, value):
        writes.append((address, value))
        registers[address] = value
        return 0, 0
    client.packet_handler.write1ByteTxRx = write
    client.packet_handler.write2ByteTxRx = write
    if consent:
        client.prepare_commissioning_mode(1, True, (100, 356))
        assert writes == [(55, 0), (9, 0), (11, 356), (9, 100), (33, 0), (55, 1)]
    else:
        with pytest.raises(Exception, match='Allow position-mode'):
            client.prepare_commissioning_mode(1, False, (100, 356))
        assert writes == []
    assert registers[55] == 1
    client.set_torque_enabled.assert_called_once_with([1], False)


def test_selected_feedback_retries_transport_but_never_masks_hardware_fault():
    client = STS3215Client([2], 'unused')
    client.check_connected = Mock()
    client._flush_input_buffer = Mock()
    data = [0] * 15
    client.packet_handler.readTxRx = Mock(side_effect=[([], -7, 0), (data, 0, 0)])
    assert client.read_commissioning_feedback(2) == (0, 0, 0)
    assert client.packet_handler.readTxRx.call_count == 2
    client.packet_handler.readTxRx = Mock(side_effect=[(data, 0, 4), (data, 0, 0)])
    with pytest.raises(Exception, match='status=4'):
        client.read_commissioning_feedback(2)
    assert client.packet_handler.readTxRx.call_count == 1
    client.packet_handler.readTxRx = Mock(side_effect=[([], -7, 4), (data, 0, 0)])
    with pytest.raises(Exception, match='status=4'):
        client.read_commissioning_feedback(2)
    assert client.packet_handler.readTxRx.call_count == 1


@pytest.mark.parametrize('field,value', [('torque_raw', 1000), ('current_ma', 0), ('step_counts', 33), ('speed_counts_s', True)])
def test_trial_budget_validation(field, value):
    with pytest.raises(ValueError):
        CommissioningCaps(**{field: value})


def test_limits_stage_precedes_angles_and_persists_without_angles(hand, tmp_path):
    source = Path(__file__).resolve().parents[1] / 'vision_teleop.json'
    settings_path = tmp_path / 'vision_teleop.json'
    settings_path.write_bytes(source.read_bytes())
    trial = session(hand, settings_path=settings_path)
    trial.prepare()
    with pytest.raises(ValueError, match='maximum endpoints'):
        trial.capture('A', 0)
    with pytest.raises(ValueError, match='maximum endpoints'):
        trial.save()
    record_limits(trial, hand)
    store = json.loads((tmp_path / 'commissioning_limits.json').read_text())
    assert store['motors']['2']['observed_counts'] == [1500, 3000]
    assert store['motors']['2']['soft_limits_counts'] == [1535, 2965]
    settings = json.loads(settings_path.read_text())
    assert settings['hardware']['position_limits_counts']['2'] == [1535, 2965]
    assert settings['hardware']['confirmed'] is False
    assert settings['hardware']['legacy_limit_import']['coordinates_confirmed'] is False
    assert hand.calibration.motor_limits_dict[2] == [None, None]
    restored = session(hand, settings_path=settings_path)
    assert restored.limits_saved
    assert restored.soft_bounds == [1535, 2965]


def test_after_saving_margin_only_inward_recovery_from_maximum_is_allowed(hand):
    trial = session(hand)
    trial.prepare()
    record_limits(trial, hand)
    hand.motor_client._pos[2] = 3000 * RAD_PER_COUNT
    with pytest.raises(ValueError, match='boundary'):
        trial.step(1)
    trial.step(-1)
    finish_step(trial)
    assert hand.motor_client._pos[2] / RAD_PER_COUNT == pytest.approx(2989)
    trial.release()


def test_unrelated_motor_failure_does_not_block_selected_motor(hand):
    hand.motor_client.read_position_velocity_current = Mock(side_effect=AssertionError('Whole-bus reads are forbidden here'))
    trial = session(hand)
    trial.prepare()
    trial.step(1)
    trial.tick()
    trial.release()


def test_real_selected_feedback_never_uses_other_motor_cache():
    client = STS3215Client([1, 2], 'unused')
    client.check_connected = Mock()
    data = [0] * 15
    data[0], data[1], data[13] = 0xD0, 7, 2
    client.packet_handler.readTxRx = Mock(return_value=(data, 0, 0))
    assert client.read_commissioning_feedback(2) == (2000, 0, 13.0)
    client.packet_handler.readTxRx.assert_called_once_with(2, 56, 15)
    client.packet_handler.readTxRx.return_value = ([], -6, 0)
    with pytest.raises(Exception, match='feedback failed'):
        client.read_commissioning_feedback(2)


def test_failed_start_is_retryable_after_torque_release_and_logs_reason(hand):
    hand.motor_client._operating_mode[2] = 0
    worker = CommissioningWorker(session(hand))
    worker._thread.join(2)
    assert worker.finished_safely
    assert 'Allow velocity-mode' in worker.snapshot()[0]
    path = Path(hand.config.calibration_path).with_name('commissioning_errors.jsonl')
    assert 'Allow velocity-mode' in json.loads(path.read_text().splitlines()[-1])['error']
