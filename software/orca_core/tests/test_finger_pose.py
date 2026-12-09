"""Independent finger retargeting, including the point pose and motor boundary checks."""
from dataclasses import replace
import json

import numpy as np
import pytest

from tests.test_commissioning import hand, recorded_settings
from tests.test_legacy_vision import make_bridge, frame
from tests.test_gestures import hand as skeleton
from orca_core.legacy_control import LegacyLimits
from orca_core.motor_poses import save_pose, pose_path
from orca_core.utils.timing import monotonic
from orca_core.vision.axis_calibration import save_sample
from orca_core.vision.demonstration import context, make_record, signature
from orca_core.vision.finger_pose import JOINTS, finger_flexion, load_finger_path
from orca_core.vision.legacy_follow import build_mappings
from orca_core.vision.follow import TrackingUnavailable


def articulated(straight=(), mcp=85, pip=90):
    points = skeleton((0, 1, 2, 3))
    for finger, base in enumerate((5, 9, 13, 17)):
        if finger in straight:
            continue
        for offset, (length, angle) in enumerate(zip((.45, .32, .25), (mcp, mcp + pip, mcp + pip + 35)), 1):
            angle = np.radians(angle)
            points[base + offset] = points[base + offset - 1] + length * np.array([0, np.cos(angle), -np.sin(angle)])
    return points


def install(hand, settings_path):
    bridge, settings, serial = make_bridge(hand, settings_path, JOINTS)
    limits = LegacyLimits(hand, settings_path)
    ids = []
    for name, fraction in [('paper', .2), ('rock', .8)]:
        motors = {}
        for joint in JOINTS:
            mid = hand.config.joint_to_motor_map[joint]
            start, span = limits.arc_for(mid, limits.directions)
            motors[str(mid)] = dict(position_counts=round(start + span * fraction) % 4096,
                                    speed_counts_s=180)
        ids.append(save_pose(hand, settings_path, None, name, motors))
    settings['finger_pose_follow'] = dict(pose_ids=ids)
    return bridge, settings, serial, limits


def test_point_extends_only_index_and_is_rotation_scale_invariant():
    points = articulated((0,))
    result = finger_flexion(points)
    assert result == pytest.approx({j: 0 if j.startswith('index_') else 1 for j in JOINTS})
    rotation, _ = np.linalg.qr(np.random.default_rng(11).normal(size=(3, 3)))
    assert finger_flexion(points @ rotation * 3.1 + [4, -9, 12]) == pytest.approx(result)
    assert finger_flexion(points * [-1, 1, 1]) == pytest.approx(result)


def test_other_fingers_cannot_change_index_and_knuckles_remain_independent():
    for straight in ((0,), (0, 1), (0, 1, 2, 3)):
        result = finger_flexion(articulated(straight))
        assert result['index_mcp'] == result['index_pip'] == 0
    claw = finger_flexion(articulated(mcp=0, pip=90))
    assert claw['index_mcp'] == 0 and claw['index_pip'] == pytest.approx(1)
    assert finger_flexion(skeleton((0, 1, 2, 3), spread=True)) == dict.fromkeys(JOINTS, 0)
    sweep = [finger_flexion(articulated(mcp=a, pip=a))['index_mcp'] for a in range(100)]
    assert np.all(np.diff(sweep) >= -1e-12) and max(np.diff(sweep)) < .02


@pytest.mark.parametrize('bad', [None, [], np.zeros((21, 3)), np.full((21, 3), np.nan)])
def test_invalid_landmarks_rejected(bad):
    with pytest.raises(ValueError):
        finger_flexion(bad)


def test_point_combines_saved_fingers_without_writes_and_obeys_wrapped_arcs(hand, recorded_settings):
    _, settings, serial, limits = install(hand, recorded_settings)
    path = load_finger_path(hand, settings, limits)
    _, mappings, _ = build_mappings(hand, settings, recorded_settings)
    targets = path.targets(finger_flexion(articulated((0,))))
    for joint, value in targets.items():
        expected = path.open[joint] if joint.startswith('index_') else path.closed[joint]
        assert mappings[joint].offset(value) == pytest.approx(expected)
        assert mappings[joint].margin <= expected <= mappings[joint].span - mappings[joint].margin
    assert serial.writes == []


def test_paired_flexion_overrides_only_the_sampled_joint(hand, recorded_settings):
    _, settings, serial, limits = install(hand, recorded_settings)
    joint = 'index_mcp'
    sig = signature(limits, hand.config.joint_to_motor_map[joint])
    start, span = sig['start'], sig['span']
    profile = context(hand, settings, recorded_settings)
    old = load_finger_path(hand, settings, limits)
    for slot, degree, fraction in (('flex_open', 20, .3), ('flex_closed', 70, .7)):
        record = make_record(slot, {'angles': {joint: degree}}, {joint: (start + round(span * fraction)) % 4096},
                             {joint: sig}, profile)
        save_sample(recorded_settings, slot, record)
    path = load_finger_path(hand, settings, limits, recorded_settings)
    _, mappings, _ = build_mappings(hand, settings, recorded_settings)
    angles = dict.fromkeys(JOINTS, 20)
    targets = path.visual_targets(angles)
    assert mappings[joint].offset(targets[joint]) == pytest.approx(round(span * .3))
    assert targets['middle_mcp'] == old.visual_targets(angles)['middle_mcp']
    assert serial.writes == []


@pytest.mark.parametrize('change', ['delete', 'missing'])
def test_reference_pose_validation_blocks_before_motor_writes(hand, recorded_settings, change):
    _, settings, serial, limits = install(hand, recorded_settings)
    path = pose_path(hand)
    data = json.loads(path.read_text(encoding='utf-8'))
    key = settings['finger_pose_follow']['pose_ids'][0]
    if change == 'delete':
        del data['poses'][key]
    else:
        del data['poses'][key]['motors']['2']
    path.write_text(json.dumps(data), encoding='utf-8')
    with pytest.raises(ValueError):
        load_finger_path(hand, settings, limits)
    assert serial.writes == []


@pytest.mark.parametrize('independent', [False, True])
def test_bridge_uses_skeleton_and_checks_only_its_reference_file(hand, recorded_settings, independent):
    bridge, settings, serial, limits = install(hand, recorded_settings)
    game_poses = pose_path(hand)
    reference = game_poses
    if independent:
        poses = json.loads(game_poses.read_text(encoding='utf-8'))['poses']
        ids = settings['finger_pose_follow']['pose_ids']
        reference = game_poses.with_name('follow_reference_poses.json')
        reference.write_text(json.dumps(dict(zip(('open', 'closed'), (poses[key] for key in ids)))), encoding='utf-8')
        settings['finger_pose_follow'] = {'source': 'follow_reference'}
    points = articulated((0,))
    def current(sequence=1):
        return replace(frame(settings, dict.fromkeys(settings['joint_mapping'], 70), sequence),
                       world_landmarks=tuple(map(tuple, points)))
    with pytest.raises(TrackingUnavailable):
        bridge.arm(hand, frame(settings))
    assert serial.writes == []
    try:
        bridge.arm(hand, current())
        bridge.prepare_tracking(lambda: (current(), 'fresh'), lambda: False)
        expected = bridge.finger_path.targets(finger_flexion(points))
        bridge.targets.update(expected)
        now = monotonic()
        bridge.last_time = now - .06
        bridge.step(replace(current(2), timestamp=now), now)
        for joint in JOINTS:
            wanted = round(bridge.mappings[joint].start + expected[joint] * 4096 / 360) % 4096
            assert bridge.feedback[joint]['target_counts'] == wanted
        writes = len(serial.writes)
        with pytest.raises(TrackingUnavailable):
            bridge.step(frame(settings, sequence=3))
        assert len(serial.writes) == writes
        if independent:
            stamp = bridge._record_stamp()
            game_poses.write_text('{}', encoding='utf-8')
            assert bridge._record_stamp() == stamp
            assert load_finger_path(hand, settings, limits).targets(finger_flexion(points)) == expected
        stamp = bridge._record_stamp()
        reference.write_text(reference.read_text(encoding='utf-8') + ' ', encoding='utf-8')
        assert bridge._record_stamp() == stamp
        contents = json.loads(reference.read_text(encoding='utf-8'))
        pose = contents['open'] if independent else contents['poses'][settings['finger_pose_follow']['pose_ids'][0]]
        pose['motors']['2']['position_counts'] += 10
        reference.write_text(json.dumps(contents), encoding='utf-8')
        now = monotonic()
        bridge.last_time = now - .06
        with pytest.raises(ValueError, match='changed'):
            bridge.step(replace(current(4), timestamp=now), now)
    finally:
        bridge.stop()
    assert all(serial.registers[hand.config.joint_to_motor_map[j]][40] == 0 for j in JOINTS)
