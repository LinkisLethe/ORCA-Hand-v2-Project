"""Legacy endpoint migration must preserve data without authorizing motion."""
import json
from pathlib import Path

import pytest

from orca_core.joint_jog import JogBridge
from orca_core.startup_checks import check_motion_settings
from orca_core.vision.follow import FollowBridge
from tests.test_vision import frame, hand, settings


ROOT = Path(__file__).resolve().parents[1]


def test_imported_intervals_match_every_original_endpoint_with_legacy_margin():
    original = json.loads((ROOT / 'servo_limits.json').read_text(encoding='utf-8'))
    settings = json.loads((ROOT / 'vision_teleop.json').read_text(encoding='utf-8'))
    hardware = settings['hardware']
    limits = hardware['position_limits_counts']
    assert set(limits) == {str(mid) for mid in range(2, 18)}
    for motor in original['motors']:
        endpoints = [point['position_counts'] for point in motor['endpoints']]
        assert limits[str(motor['id'])] == [min(endpoints) + 35, max(endpoints) - 35]
    assert hardware['legacy_limit_import']['margin_counts'] == 35
    assert hardware['legacy_limit_import']['coordinates_confirmed'] is False
    assert hardware['confirmed'] is False
    assert hardware['load_protection'] == {}
    assert settings['manual_wrist']['confirmed'] is False


@pytest.mark.parametrize('manual', [False, True])
def test_unverified_legacy_coordinates_block_motion_even_with_global_confirmation(hand, settings, manual):
    settings['hardware']['legacy_limit_import'] = {'coordinates_confirmed': False}
    bridge = JogBridge(settings) if manual else FollowBridge(settings)
    with pytest.raises(ValueError, match='Legacy limits loaded'):
        if manual:
            bridge.arm_joints(hand, ['index_mcp'])
        else:
            bridge.arm(hand, frame())
    assert not hand.events
    assert not bridge.active


def test_readiness_distinguishes_imported_data_from_coordinate_confirmation(tmp_path):
    settings = json.loads((ROOT / 'vision_teleop.json').read_text(encoding='utf-8'))
    settings['tracker_backend'] = 'local'
    path = tmp_path / 'vision_teleop.json'
    path.write_text(json.dumps(settings), encoding='utf-8')
    rows = {name: (ready, detail) for name, ready, detail in check_motion_settings(path, range(1, 18))}
    assert not rows['Legacy limit coordinates'][0]
    assert '35 counts' in rows['Legacy limit coordinates'][1]
    assert 'Missing motors [1]' in rows['Position soft limits'][1]
    assert not rows['Hardware confirmation'][0]
