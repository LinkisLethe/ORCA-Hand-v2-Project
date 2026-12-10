import json

import pytest

from tests.test_commissioning import hand, recorded_settings
from tests.test_thumb_root import install_path
from tests.test_legacy_vision import frame
from orca_core.hardware.sts3215_client import RAD_PER_COUNT
from orca_core.legacy_control import LegacyLimits
from orca_core.utils.timing import monotonic
from orca_core.vision.legacy_follow import mapping_path


def limited_bridge(hand, path):
    bridge, settings, serial, limits = install_path(hand, path)
    settings.pop('thumb_root_hold')
    settings['joint_mapping'] = {j: settings['joint_mapping'][j] for j in ('thumb_abd', 'index_pip')}
    settings['visual_position_limits_counts'] = {'thumb_abd': [3000, 3200]}
    mapping_path(path).write_text(json.dumps({'thumb_abd': {'direction_at_max': limits.directions[14]}}))
    hand.motor_client._pos[14] = 3100 * RAD_PER_COUNT
    hand.motor_client._pos[2] = 2400 * RAD_PER_COUNT
    return bridge, settings, serial, limits


@pytest.mark.parametrize('start', [2950, 3100, 3250])
@pytest.mark.parametrize('angle', [-180, 180])
@pytest.mark.parametrize('mapping_type', ['endpoints', 'sampled'])
def test_visual_thumb_target_and_motion_stay_in_requested_range(hand, recorded_settings, start, angle, mapping_type):
    bridge, settings, serial, original_limits = limited_bridge(hand, recorded_settings)
    if mapping_type == 'sampled':
        from orca_core.vision.axis_calibration import save_sample
        from orca_core.vision.demonstration import context, signature, make_record
        for slot, value, position in (('thumb_spread_near', 12, 2950), ('thumb_spread_far', 45, 3250)):
            record = make_record(slot, {'angles': {'thumb_abd': value}}, {'thumb_abd': position},
                                 {'thumb_abd': signature(original_limits, 14)},
                                 context(hand, settings, recorded_settings))
            save_sample(recorded_settings, slot, record)
    hand.motor_client._pos[14] = start * RAD_PER_COUNT
    try:
        bridge.arm(hand, frame(settings))
        controller = bridge.controllers['thumb_abd']
        assert controller.limits.arc_for(14, controller.directions) == (2980, 240)
        # The new limit is private to following, not saved into calibration.
        assert LegacyLimits(hand, recorded_settings).arc_for(14, original_limits.directions) == original_limits.arc_for(14, original_limits.directions)
        assert bridge.controllers['index_pip'].limits.arc_for(2, controller.directions) == original_limits.arc_for(2, original_limits.directions)
        entered = 3000 <= start <= 3200
        for sequence in range(1, 240):
            now = monotonic()
            bridge.last_time = now - .06
            bridge.step(frame(settings, {'thumb_abd': angle, 'index_pip': 107}, sequence, now), now)
            row = bridge.feedback['thumb_abd']
            assert 3000 <= row['target_counts'] <= 3200
            position = row['position_counts']
            if entered:
                assert 3000 <= position <= 3200
            entered = entered or 3000 <= position <= 3200
        assert entered
        assert 3000 <= bridge.feedback['thumb_abd']['position_counts'] <= 3200
    finally:
        bridge.stop()
    assert serial.registers[14][46] == serial.registers[14][40] == 0


@pytest.mark.parametrize('bounds', [[3200, 3000], [3000.0, 3200], [False, 3200], [0, 100], [3000]])
def test_invalid_visual_limits_fail_before_motor_writes(hand, recorded_settings, bounds):
    bridge, settings, serial, _ = limited_bridge(hand, recorded_settings)
    settings['visual_position_limits_counts']['thumb_abd'] = bounds
    with pytest.raises(ValueError, match='visual position limits'):
        bridge.arm(hand, frame(settings))
    assert not serial.writes
    assert bridge.hand is None


def test_visual_limits_restrict_more_tightly_than_a_saved_coupled_path(hand, recorded_settings):
    bridge, settings, serial, _ = install_path(hand, recorded_settings)
    settings['visual_position_limits_counts'] = {'thumb_abd': [3000, 3200]}
    with pytest.raises(ValueError, match='Linked thumb pose exceeds visual following limits'):
        bridge.arm(hand, frame(settings))
    assert not serial.writes


