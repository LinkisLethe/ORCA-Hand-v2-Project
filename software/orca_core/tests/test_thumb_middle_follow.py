import pytest

from tests.test_commissioning import hand, recorded_settings
from tests.test_legacy_vision import make_bridge, frame
from orca_core.hardware.sts3215_client import RAD_PER_COUNT
from orca_core.utils.timing import monotonic
from orca_core.vision.demonstration import context, signature, make_record, save_store
from orca_core.vision.legacy_follow import build_mappings


def middle_samples(hand, path):
    bridge, settings, serial = make_bridge(hand, path, ('thumb_mcp', 'index_pip'))
    limits, _, _ = build_mappings(hand, settings, path)
    sigs = {joint: signature(limits, motor) for joint, motor in (('thumb_mcp', 15), ('index_pip', 2))}
    sig = sigs['thumb_mcp']
    straight = (sig['start'] + round(sig['span'] * .75)) % 4096
    bent = (sig['start'] + round(sig['span'] * .25)) % 4096
    rows = []
    for name, angle, position, other in (('Thumb middle straight', -21, straight, 0), ('Thumb middle flexed', 14, bent, 90)):
        rows.append(make_record(name, {'angles': {'thumb_mcp': angle, 'index_pip': other}},
                                {'thumb_mcp': position, 'index_pip': 2800 if other == 0 else 1900},
                                sigs, context(hand, settings, path)))
    save_store(path, {'version': 1, 'enabled': True, 'method': 'pose_learning_v2', 'poses': rows})
    hand.motor_client._pos[15] = straight * RAD_PER_COUNT
    hand.motor_client._pos[2] = 2400 * RAD_PER_COUNT
    return bridge, settings, serial, straight, bent, rows


@pytest.mark.parametrize('other_angle', [0, 90])
def test_middle_returns_to_taught_straight_position_independent_of_other_fingers(
        hand, recorded_settings, other_angle, monkeypatch):
    bridge, settings, serial, straight, bent, _ = middle_samples(hand, recorded_settings)
    clock = [monotonic()]
    monkeypatch.setattr('orca_core.vision.legacy_follow.monotonic', lambda: clock[0])
    try:
        bridge.arm(hand, frame(settings, stamp=clock[0]))
        assert not hasattr(bridge.mappings['thumb_mcp'], 'model')
        assert hasattr(bridge.mappings['index_pip'], 'model')
        sequence = 0
        for angle, goal in [(14, bent), (-21, straight)] * 2:
            # A previous accepted angle only 3 degrees from straight must not
            # prevent reaching the operator's recorded endpoint.
            if angle == -21:
                bridge._accepted_angles['thumb_mcp'] = -18
            for _ in range(300):
                sequence += 1
                # Advance the shared frame/bridge clock so reversal settling and
                # target smoothing see the same interval on every platform.
                clock[0] += .06
                now = clock[0]
                bridge.step(frame(settings, {'thumb_mcp': angle, 'index_pip': other_angle}, sequence, now), now)
                row = bridge.feedback['thumb_mcp']
                assert row['accepted_deg'] == angle
                if abs(row['target_counts'] - goal) <= 1 and abs(row['position_counts'] - goal) <= 11:
                    break
            else:
                pytest.fail(f'Middle joint did not reach {goal}: {row}')
        assert bridge.feedback['thumb_mcp']['target_counts'] == straight
    finally:
        bridge.stop()
    assert serial.registers[15][46] == serial.registers[15][40] == 0


def test_changed_middle_calibration_cannot_reuse_old_straight_pose(hand, recorded_settings):
    _, settings, serial, _, _, rows = middle_samples(hand, recorded_settings)
    for row in rows:
        row['joints']['thumb_mcp']['signature']['span'] += 1
    save_store(recorded_settings, {'version': 1, 'enabled': True, 'method': 'pose_learning_v2', 'poses': rows})
    _, mappings, skipped = build_mappings(hand, settings, recorded_settings)
    assert 'thumb_mcp' not in mappings and 'thumb_mcp' in skipped
    assert 'index_pip' in mappings
    assert not serial.writes
