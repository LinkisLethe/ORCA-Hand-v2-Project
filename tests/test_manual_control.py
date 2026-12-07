"""Direct manual movement remains selected, bounded, and independently stoppable."""
import json
import threading
import time
from unittest.mock import Mock

import pytest

from tests.test_commissioning import hand, recorded_settings
from orca_core.commissioning import CommissioningCaps, CommissioningSession, read_limit_store
from orca_core.hardware.sts3215_client import RAD_PER_COUNT
from orca_core.manual_control import RawJogWorker, motor_records


def wait_for(worker, predicate):
    deadline = time.perf_counter() + 3
    while time.perf_counter() < deadline:
        worker.heartbeat()
        if predicate():
            return
        threading.Event().wait(0.01)
    pytest.fail(f'Worker timeout: {worker.snapshot()}')


def test_direction_labels_follow_counts_not_an_assumed_flexion_sign(hand, recorded_settings):
    rows = {row['motor']: row for row in motor_records(hand, recorded_settings)}
    assert (rows[2]['left'], rows[2]['right']) == ('Inward', 'Outward')
    assert (rows[3]['left'], rows[3]['right']) == ('Outward', 'Inward')
    assert rows[1]['lower'] is None


def test_confirmed_cross_zero_direction_keeps_each_label_with_its_count(hand, recorded_settings):
    from orca_core.manual_limits import confirm_direction
    from orca_core.commissioning import recorded_endpoints
    points = recorded_endpoints(hand, 'middle_pip', recorded_settings)
    confirm_direction(hand, 9, points, points['lower']['direction'])
    row = next(row for row in motor_records(hand, recorded_settings) if row['motor'] == 9)
    assert (row['left'], row['lower']) == (points['upper']['direction'], points['upper']['position_counts'])
    assert (row['right'], row['upper']) == (points['lower']['direction'], points['lower']['position_counts'])


def test_direct_multi_joint_step_requires_neither_wrist_nor_angle_calibration(hand, recorded_settings):
    worker = RawJogWorker(hand, recorded_settings, ['index_pip', 'index_mcp'], 1)
    try:
        wait_for(worker, lambda: worker.snapshot()[1])
        assert not hand.is_calibrated()
        assert hand.motor_client._pos[2] / RAD_PER_COUNT == pytest.approx(2011)
        assert hand.motor_client._pos[3] / RAD_PER_COUNT == pytest.approx(2011)
        assert not hand.motor_client._torque_enabled[1]
        assert worker.step(-1)
        wait_for(worker, lambda: worker.snapshot()[1])
        assert hand.motor_client._pos[2] / RAD_PER_COUNT == pytest.approx(2000)
    finally:
        worker.close()
    assert not any(hand.motor_client._torque_enabled.values())


def test_group_boundary_preflight_sends_no_partial_move(hand, recorded_settings):
    hand.motor_client._pos[3] = 3029 * RAD_PER_COUNT
    writer = hand.motor_client.write_manual_velocity = Mock()
    worker = RawJogWorker(hand, recorded_settings, ['index_pip', 'index_mcp'], 1)
    worker._thread.join(2)
    assert not worker.engaged
    assert 'Motor 3' in worker.snapshot()[0]
    assert all(call.args[1] == 0 for call in writer.call_args_list)
    assert not any(hand.motor_client._torque_enabled.values())


def test_multi_joint_current_fault_releases_all_selected_and_stays_latched(hand, recorded_settings):
    worker = RawJogWorker(hand, recorded_settings, ['index_pip', 'index_mcp'], 1)
    try:
        wait_for(worker, lambda: worker.snapshot()[1])
        hand.motor_client._cur[3] = 200
        worker._thread.join(2)
        assert not worker.engaged
        assert 3 in hand.motor_client.load_faults
        assert 2 not in hand.motor_client.load_faults
        assert not any(hand.motor_client._torque_enabled.values())
        with pytest.raises(ValueError, match='latched'):
            RawJogWorker(hand, recorded_settings, ['index_mcp'], 1)
    finally:
        worker.close()


def test_manual_ui_lease_releases_every_selected_motor(hand, recorded_settings):
    worker = RawJogWorker(hand, recorded_settings, ['index_pip', 'index_mcp'], 1)
    wait_for(worker, lambda: worker.snapshot()[1])
    worker._thread.join(2)
    assert not worker.engaged
    assert 'ui_timeout' in worker.snapshot()[0]
    assert not any(hand.motor_client._torque_enabled.values())


def test_released_fault_on_one_motor_does_not_block_another(hand, recorded_settings):
    hand.motor_client._latch_load_fault(3, 'commissioning_current_cutoff', 1)
    hand.motor_client._enforce_load_faults()
    worker = RawJogWorker(hand, recorded_settings, ['index_pip'], 1)
    try:
        wait_for(worker, lambda: worker.snapshot()[1])
        assert hand.motor_client._pos[2] / RAD_PER_COUNT == pytest.approx(2011)
        assert 2 not in hand.motor_client.load_faults
        assert not hand.motor_client._torque_enabled[3]
        with pytest.raises(ValueError, match='Motor 3: commissioning_current_cutoff'):
            RawJogWorker(hand, recorded_settings, ['index_mcp'], 1)
    finally:
        worker.close()


def test_unconfirmed_fault_release_still_blocks_other_motors(hand, recorded_settings):
    hand.motor_client._latch_load_fault(3, 'commissioning_release_failed', 1)
    with pytest.raises(ValueError, match='Motor 3: commissioning_release_failed / torque release unconfirmed'):
        RawJogWorker(hand, recorded_settings, ['index_pip'], 1)
    assert not any(hand.motor_client._torque_enabled.values())


def test_manual_fault_report_retains_triggering_current_and_target(hand, recorded_settings):
    worker = RawJogWorker(hand, recorded_settings, ['index_pip'], 1)
    try:
        wait_for(worker, lambda: worker.snapshot()[1])
        hand.motor_client._cur[2] = 180
        worker._thread.join(2)
        message = worker.snapshot()[0]
        assert 'Motor 2' in message and '180.0 mA' in message
        report = json.loads(recorded_settings.with_name('commissioning_errors.jsonl').read_text().splitlines()[-1])
        assert report['sample']['current_ma'] == 180
        assert report['temporary_caps']['torque_raw'] is None
        assert report['faults']['2']['reason'] == 'commissioning_current_cutoff'
        assert 'current_cutoff' in report['error']
    finally:
        worker.close()


def test_labelled_mark_replaces_endpoint_and_keeps_current_and_history(hand, recorded_settings):
    trial = CommissioningSession(hand, 'index_pip', (1559, 3096), CommissioningCaps(), settings_path=recorded_settings)
    trial.endpoint_editing = True
    trial.prepare()
    hand.motor_client._cur[2] = 13
    trial.mark_endpoint('lower', 'Index distal', 'Fold', 'Rechecked endpoint', 35)
    entry = read_limit_store(hand)['motors']['2']
    assert entry['observed_counts'] == [2000, 3096]
    assert entry['soft_limits_counts'] == [2035, 3061]
    assert entry['endpoints']['lower']['current_ma'] == 13
    assert entry['endpoints']['lower']['direction'] == 'Fold'
    assert not entry.get('pending_endpoints')
    rows = {row['motor']: row for row in motor_records(hand, recorded_settings)}
    assert rows[2]['label'] == 'Index distal'
    assert rows[2]['left'] == 'Fold'
    history = recorded_settings.with_name('commissioning_samples.jsonl')
    assert json.loads(history.read_text().splitlines()[-1])['kind'] == 'limit_mark'
    assert not any(hand.motor_client._torque_enabled.values())


def test_partial_wrist_mark_survives_restart_and_never_enables_control(hand, recorded_settings):
    trial = CommissioningSession(hand, 'wrist', (1900, 2300), CommissioningCaps(), settings_path=recorded_settings)
    trial.prepare()
    trial.mark_endpoint('lower', 'Wrist', 'Clockwise', '', 35)
    restored = CommissioningSession(hand, 'wrist', (1900, 2300), CommissioningCaps(), settings_path=recorded_settings)
    assert restored.endpoints['lower']['position_counts'] == 2000
    assert not restored.limits_saved
    with pytest.raises(ValueError, match='record both endpoints'):
        RawJogWorker(hand, recorded_settings, ['wrist'], 1)
    hand.motor_client._pos[1] = 2250 * RAD_PER_COUNT
    restored.prepare()
    restored.mark_endpoint('upper', 'Wrist', 'Counterclockwise', '', 35)
    assert read_limit_store(hand)['motors']['1']['soft_limits_counts'] == [2035, 2215]


def test_automatic_margin_fits_a_small_recorded_range(hand, recorded_settings):
    trial = CommissioningSession(hand, 'wrist', (1900, 2300), CommissioningCaps(), settings_path=recorded_settings)
    trial.prepare()
    trial.mark_endpoint('lower', 'Wrist', 'Clockwise', '', None)
    hand.motor_client._pos[1] = 2050 * RAD_PER_COUNT
    trial.mark_endpoint('upper', 'Wrist', 'Counterclockwise', '', None)
    entry = read_limit_store(hand)['motors']['1']
    assert entry['margin_counts'] == 12
    assert entry['soft_limits_counts'] == [2012, 2038]


def test_calibration_can_reach_recorded_endpoint_but_manual_control_keeps_margin(hand, recorded_settings):
    trial = CommissioningSession(hand, 'index_pip', (1559, 3096), CommissioningCaps(), settings_path=recorded_settings)
    assert not trial.allowed_move(3060, 3071)
    trial.endpoint_editing = True
    assert trial.allowed_move(3060, 3071)
    assert not trial.allowed_move(3090, 3101)


@pytest.mark.parametrize('joint,mid,start', [('index_pip', 2, 2000), ('middle_pip', 9, 3266)])
def test_hold_moves_more_than_one_step_and_release_stops_each_finger(hand, recorded_settings, joint, mid, start):
    from orca_core.manual_limits import direction_path
    direction_path(hand).unlink()
    hand.motor_client._pos[mid] = start * RAD_PER_COUNT
    worker = RawJogWorker(hand, recorded_settings, [joint], 1)
    try:
        wait_for(worker, lambda: worker.snapshot()[1])
        assert worker.hold(1, 180)
        wait_for(worker, lambda: worker.snapshot()[2][joint]['position_counts'] >= start + 40)
        assert hand.motor_client._manual_velocity[mid] == 180
    finally:
        worker.close()
    assert hand.motor_client._manual_velocity[mid] == 0
    assert not hand.motor_client._torque_enabled[mid]
    assert worker.snapshot()[0] == 'Stopped / Selected joint torque released'
    assert not hand.motor_client.load_faults


def test_released_hold_cannot_start_after_slow_setup(hand, recorded_settings, monkeypatch):
    entered, proceed = threading.Event(), threading.Event()
    original = CommissioningSession.prepare
    def slow_prepare(session, **kwargs):
        entered.set()
        assert proceed.wait(2)
        return original(session, **kwargs)
    monkeypatch.setattr(CommissioningSession, 'prepare', slow_prepare)
    writer = Mock(wraps=hand.motor_client.write_manual_velocity)
    hand.motor_client.write_manual_velocity = writer
    worker = RawJogWorker(hand, recorded_settings, ['index_pip'], 1)
    try:
        assert entered.wait(1)
        assert worker.hold(1)
        worker.stop()
    finally:
        proceed.set()
        worker.close()
    assert all(call.args[1] == 0 for call in writer.call_args_list)
    assert not hand.motor_client._torque_enabled[2]


def test_hold_stops_at_each_motor_limit_independently(hand, recorded_settings):
    hand.motor_client._pos[2] = 3035 * RAD_PER_COUNT
    writer = Mock(wraps=hand.motor_client.write_manual_velocity)
    hand.motor_client.write_manual_velocity = writer
    worker = RawJogWorker(hand, recorded_settings, ['index_pip', 'index_mcp'], 1)
    try:
        assert worker.hold(1)
        wait_for(worker, lambda: bool(worker.snapshot()[2]) and
                 worker.snapshot()[2]['index_pip']['target'] is None)
        rows = worker.snapshot()[2]
        assert rows['index_pip']['position_counts'] <= 3061
        assert rows['index_mcp']['target'] is not None
        assert hand.motor_client._manual_velocity[2] == 0
        assert not hand.motor_client._torque_enabled[2]
        assert hand.motor_client._manual_velocity[3] == 180
        assert any(call.args == (2, 30) for call in writer.call_args_list)
    finally:
        worker.close()


def test_middle_tip_hold_crosses_zero_and_stops_at_confirmed_margin(hand, recorded_settings):
    from orca_core.commissioning import recorded_endpoints
    from orca_core.manual_limits import confirm_direction
    confirm_direction(hand, 9, recorded_endpoints(hand, 'middle_pip', recorded_settings), 'Outward')
    hand.motor_client._pos[9] = 4090 * RAD_PER_COUNT
    worker = RawJogWorker(hand, recorded_settings, ['middle_pip'], 1)
    try:
        worker.hold(1)
        wait_for(worker, lambda: 'Limit reached' in worker.snapshot()[0])
        assert 10 <= worker.snapshot()[2]['middle_pip']['position_counts'] <= 16
        assert not hand.motor_client._torque_enabled[9]
        assert not hand.motor_client.load_faults
    finally:
        worker.close()
