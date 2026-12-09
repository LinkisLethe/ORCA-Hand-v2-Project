"""Offline checks for the conversion from actual encoder readings to display angles."""
import json
import shutil
from threading import Event
from unittest.mock import Mock

from orca_core.hand_factory import load_hand
from orca_core.launcher import DEFAULT_HAND_CONFIG
from orca_core.live_view import feedback_angles, read_joint_maps


def test_live_3d_uses_current_limits_and_rejects_old_angle_samples(tmp_path):
    directory = tmp_path / 'hand'
    shutil.copytree(DEFAULT_HAND_CONFIG.parent, directory)
    hand = load_hand(config_path=str(directory / 'config.yaml'), engage_feedback=False, engage_sensors=False)
    settings = tmp_path / 'servo_debug.json'
    ranges = {'index_mcp': (-20, 100), 'index_abd': (-25, 30), 'wrist': (-65, 35)}
    measured, estimated = read_joint_maps(hand, settings, ranges)
    assert not measured  # The shipped index samples predate the current limit marks.
    assert set(estimated) == {'index_mcp'}
    client = Mock()
    client.try_read_position_counts.side_effect = (533, 3172)
    assert feedback_angles(client, measured, estimated, Event()) == ({'index_mcp': -20}, {'index_mcp'})
    assert feedback_angles(client, measured, estimated, Event()) == ({'index_mcp': 100}, {'index_mcp'})

    path = directory / 'vision_angle_samples.json'
    signature = {'motor': 3, 'endpoints': {'Outward': 533, 'Inward': 3172}, 'positive_direction': 'Outward'}
    path.write_text(json.dumps({'joints': {'index_mcp': [
        {'position_counts': 3500, 'angle_deg': 55, 'calibration': signature},
        {'position_counts': 4040, 'angle_deg': 25, 'calibration': signature},
    ]}}), encoding='utf-8')
    measured, estimated = read_joint_maps(hand, settings, ranges)
    client.try_read_position_counts.side_effect = (3770, None)
    assert feedback_angles(client, measured, estimated, Event()) == ({'index_mcp': 40}, set())
    assert feedback_angles(client, measured, estimated, Event()) == ({}, set())
