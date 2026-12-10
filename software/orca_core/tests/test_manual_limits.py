"""The original circular-direction workflow must survive the new UI."""
from unittest.mock import Mock

import pytest

from orca_core.commissioning import CommissioningSession, CommissioningCaps, recorded_endpoints
from orca_core.manual_limits import ManualArc, confirm_direction, direction_path, arc_for
from orca_core.hardware.sts3215_client import RAD_PER_COUNT
from tests.test_commissioning import hand, recorded_settings, finish_step


def test_direction_probe_does_not_infer_an_arc_or_cross_either_endpoint():
    arc = ManualArc((('Outward', 51), ('Inward', 2358)))
    assert arc.positive is None
    assert arc.allows(3266, 3277)
    assert arc.allows(3266, 3255)
    assert arc.allows(4090, 4101)
    assert not arc.allows(40, 51)
    assert not arc.allows(2369, 2358)
    assert arc.positive is None


def test_confirmed_direction_selects_cross_zero_arc():
    arc = ManualArc((('Outward', 51), ('Inward', 2358)), 'Outward')
    assert arc.start_and_span == (2358, 1789)
    assert arc.contains(3266)
    assert not arc.contains(1000)
    assert arc.allows(4090, 4101)
    assert arc.allows(10, 21)
    assert arc.allows(10, 31)
    assert not arc.allows(10, 32)


def test_unknown_motor_9_can_probe_without_rewriting_endpoint_data(hand, recorded_settings):
    direction_path(hand).unlink()
    hand.motor_client._pos[9] = 3266 * RAD_PER_COUNT
    trial = CommissioningSession(hand, 'middle_pip', (51, 2358), CommissioningCaps(), True, recorded_settings)
    assert trial.manual_arc.positive is None
    trial.prepare()
    trial.step(1)
    finish_step(trial)
    assert trial.sample['position_counts'] == 3277
    assert not direction_path(hand).exists()
    assert [trial.low, trial.high] == [51, 2358]
    assert not hand.motor_client._torque_enabled[9]


def test_saved_direction_allows_count_zero_crossing_and_reload(hand, recorded_settings):
    points = recorded_endpoints(hand, 'middle_pip', recorded_settings)
    confirm_direction(hand, 9, points, 'Outward')
    hand.motor_client._pos[9] = 4090 * RAD_PER_COUNT
    trial = CommissioningSession(hand, 'middle_pip', (51, 2358), CommissioningCaps(), True, recorded_settings)
    trial.prepare()
    trial.step(1)
    finish_step(trial)
    assert trial.sample['position_counts'] == 5
    assert trial.move_delta == pytest.approx(11)
    assert not hand.motor_client._torque_enabled[9]
    assert arc_for(hand, 9, points).positive == 'Outward'
    points['lower']['position_counts'] = 60
    assert arc_for(hand, 9, points).positive is None


def test_unknown_direction_does_not_send_step_past_a_recorded_stop(hand, recorded_settings):
    direction_path(hand).unlink()
    hand.motor_client._pos[9] = 2370 * RAD_PER_COUNT
    trial = CommissioningSession(hand, 'middle_pip', (51, 2358), CommissioningCaps(), True, recorded_settings)
    trial.prepare()
    hand.motor_client.write_manual_velocity = Mock()
    with pytest.raises(ValueError, match='boundary'):
        trial.step(-1)
    hand.motor_client.write_manual_velocity.assert_not_called()
