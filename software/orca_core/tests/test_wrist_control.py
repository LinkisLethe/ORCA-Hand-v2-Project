import copy

import pytest

from orca_core.joint_jog import JOINT_LABELS, JogBridge, wrist_bounds
from tests.test_vision import hand, settings


def test_wrist_is_listed_and_defaults_to_unmeasured_lock(hand, settings):
    assert 'wrist' in JOINT_LABELS
    hand.config.joint_to_motor_map['wrist'] = 1
    with pytest.raises(ValueError, match='unmeasured'):
        JogBridge(settings).arm_joints(hand, ['wrist'])
    assert not hand.events
    # The new lock applies only when the wrist is selected.
    bridge = JogBridge(settings)
    bridge.arm_joints(hand, ['index_mcp'])
    bridge.stop()


@pytest.mark.parametrize('bounds', [None, [0], [90, -90], [0, 181], [-91, 90],
                                   [float('nan'), 90], [False, 90]])
def test_invalid_or_more_than_half_turn_is_rejected_before_enable(hand, settings, bounds):
    hand.config.joint_to_motor_map['wrist'] = 1
    settings['manual_wrist'] = {'confirmed': True, 'joint_limits_deg': bounds}
    with pytest.raises(ValueError):
        JogBridge(settings).arm_joints(hand, ['wrist', 'index_mcp'])
    assert not hand.events


def test_wrist_requires_motor_one_and_does_not_assume_a_zero(settings):
    settings['manual_wrist'] = {'confirmed': True, 'joint_limits_deg': [25, 205]}
    assert wrist_bounds(settings, {'wrist': 1}) == (25, 205)
    with pytest.raises(ValueError, match='motor 1'):
        wrist_bounds(settings, {'wrist': 2})


def test_wrist_steps_clamp_to_intersection_with_calibrated_rom(hand, settings, monkeypatch):
    hand.config.joint_to_motor_map['wrist'] = 1
    settings['manual_wrist'] = {'confirmed': True, 'joint_limits_deg': [-80, 80]}
    # Inspect the requested bounds at the shared guard, without assuming encoder endpoints.
    captured = {}
    def shared_arm(bridge, hand, frame, cancelled):
        captured.update(copy.deepcopy(bridge.settings['joint_mapping']))
        bridge.hand, bridge.active = hand, True
        bridge.targets, bridge.bounds = {'wrist': 59.9}, {'wrist': (-60, 60)}
    monkeypatch.setattr('orca_core.vision.follow.FollowBridge.arm', shared_arm)
    hand.set_joint_positions = lambda positions: hand.commands.append(dict(positions))
    bridge = JogBridge(settings)
    bridge.arm_joints(hand, ['wrist'])
    assert captured['wrist'] == {'min_deg': -80, 'max_deg': 80}
    bridge.move(1)
    assert hand.commands[-1] == {'wrist': 60}
    bridge.targets['wrist'] = -59.9
    bridge.move(-1)
    assert hand.commands[-1] == {'wrist': -60}
