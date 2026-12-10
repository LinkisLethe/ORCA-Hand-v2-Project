import copy
import json

import pytest

from tests.test_commissioning import hand, recorded_settings
from tests.test_legacy_vision import make_bridge, frame
from orca_core.commissioning import recorded_endpoints
from orca_core.manual_limits import confirm_direction
from orca_core.motor_poses import save_pose, pose_path
from orca_core.legacy_control import LegacyLimits
from orca_core.hardware.sts3215_client import RAD_PER_COUNT
from orca_core.utils.timing import monotonic
from orca_core.vision.thumb_root import ThumbRootPath, load_root_path
from orca_core.vision.legacy_follow import EndpointMapping, build_mappings
from orca_core.vision.demonstration import DemonstrationMapping, context, signature, make_record, save_store
from orca_core.vision.axis_calibration import save_sample
from orca_core.vision.pose_learning import LearnedMapping


def test_paired_path_not_independent_rectangle_and_wraps():
    path = ThumbRootPath([dict(thumb_abd=100, thumb_cmc=300, index_pip=900),
                          dict(thumb_abd=300, thumb_cmc=200, index_pip=100)],
                         dict(thumb_abd=(3900, 500), thumb_cmc=(0, 500), index_pip=(0, 1000)))
    for t in (-1, 0, .25, .5, .75, 1, 2):
        targets = path.targets(t)
        a = LegacyLimits.position_offset(targets['thumb_abd'], (3900, 500))
        b = targets['thumb_cmc']
        assert (a - 100) / 200 == pytest.approx((300 - b) / 100)
        assert 100 <= a <= 300 and 200 <= b <= 300
        assert path.contains(targets, 1)
    # Both coordinates individually in range is insufficient: they must be paired.
    assert not path.contains(dict(thumb_abd=(3900 + 100) % 4096, thumb_cmc=200), 11)


def test_path_corridor_accepts_both_motors_within_controller_deadband():
    path = ThumbRootPath([dict(thumb_cmc=864, thumb_abd=3127, index_pip=900),
                          dict(thumb_cmc=783, thumb_abd=3222, index_pip=100)],
                         dict(thumb_cmc=(0, 1000), thumb_abd=(0, 4000), index_pip=(0, 1000)))
    # Asymmetric slopes and integer rounding used to make some of these pairs
    # fail the least-squares corridor, although neither controller would move.
    for progress in (0, .1, .25, .5, .75, .9, 1):
        target = path.targets(progress)
        for cmc_error in (-11, 0, 11):
            for abd_error in (-11, 0, 11):
                actual = dict(thumb_cmc=target['thumb_cmc'] + cmc_error,
                              thumb_abd=target['thumb_abd'] + abd_error)
                assert path.contains(actual, 11)
    assert not path.contains(dict(thumb_cmc=864, thumb_abd=3222), 11)


def install_path(hand, settings_path):
    bridge, settings, serial = make_bridge(hand, settings_path, ('thumb_cmc', 'thumb_abd', 'index_pip'))
    points = copy.deepcopy(recorded_endpoints(hand, 'thumb_abd', settings_path))
    for point in points.values():
        point['direction'] = {'Left': 'Up', 'Right': 'Down'}.get(point['direction'], point['direction'])
    confirm_direction(hand, 14, points, points['upper']['direction'])
    limits = LegacyLimits(hand, settings_path)
    keys = []
    for name, fractions in [('paper', {14: .25, 17: .75, 2: .8}), ('rock', {14: .65, 17: .35, 2: .2})]:
        motors = {}
        for motor, fraction in fractions.items():
            start, span = limits.arc_for(motor, limits.directions)
            motors[str(motor)] = dict(position_counts=round(start + span * fraction) % 4096, speed_counts_s=180)
        keys.append(save_pose(hand, settings_path, None, name, motors))
    settings['thumb_root_hold'] = dict(pose_ids=keys)
    return bridge, settings, serial, limits


def test_resolves_saved_pair_rejects_changed_calibration_without_writes(hand, recorded_settings):
    _, settings, serial, limits = install_path(hand, recorded_settings)
    path = load_root_path(hand, settings, limits)
    assert path.targets(0) != path.targets(1)
    _, maps, skipped = build_mappings(hand, settings, recorded_settings)
    assert 'thumb_abd' in maps and 'thumb_abd' not in skipped
    assert not serial.writes
    stored = json.loads(pose_path(hand).read_text())
    stored['poses'][settings['thumb_root_hold']['pose_ids'][0]]['motors']['14']['calibration']['positive_direction'] = 'bad'
    pose_path(hand).write_text(json.dumps(stored))
    with pytest.raises(ValueError, match='calibration changed'):
        load_root_path(hand, settings, limits)
    assert not serial.writes


def test_root_path_missing_visual_reference_fails_before_arming(hand, recorded_settings):
    bridge, settings, serial, _ = install_path(hand, recorded_settings)
    settings['joint_mapping'] = {j: settings['joint_mapping'][j] for j in ('thumb_cmc', 'thumb_abd')}
    with pytest.raises(ValueError, match='no four-finger flexion targets'):
        build_mappings(hand, settings, recorded_settings)
    with pytest.raises(ValueError, match='no four-finger flexion targets'):
        bridge.arm(hand, frame(settings))
    assert bridge.hand is None
    assert not serial.writes


def test_root_path_outside_measured_coverage_rejected_before_bus_setup(hand, recorded_settings, monkeypatch):
    from types import SimpleNamespace
    from orca_core.vision.collision_guard import CollisionGuard, MeasuredMapping
    bridge, settings, serial, limits = install_path(hand, recorded_settings)
    _, mappings, _ = build_mappings(hand, settings, recorded_settings)
    root = mappings['thumb_cmc']
    start, span = root.start, root.span
    mappings['thumb_cmc'] = MeasuredMapping(root.motor, start, span,
        [dict(position_counts=round(start + span * f) % 4096, angle_deg=angle)
         for f, angle in ((.45, 0), (.55, 45))])
    monkeypatch.setattr(CollisionGuard, 'create', lambda *a: SimpleNamespace(maps=mappings))
    with pytest.raises(ValueError, match='measured collision-angle coverage'):
        bridge.arm(hand, frame(settings))
    assert bridge.hand is None
    assert not serial.writes


def test_root_targets_stay_coupled_ignore_visual_root_and_hold_other_motors_until_ready(hand, recorded_settings):
    bridge, settings, serial, limits = install_path(hand, recorded_settings)
    path = load_root_path(hand, settings, limits)
    for joint, motor in (('thumb_abd', 14), ('thumb_cmc', 17)):
        start, span = limits.arc_for(motor, limits.directions)
        hand.motor_client._pos[motor] = ((start + round(span * .1)) % 4096) * RAD_PER_COUNT
    try:
        bridge.arm(hand, frame(settings))
        now = monotonic()
        bridge.last_time = now - .06
        bridge.step(frame(settings, {'index_pip': 85, 'thumb_cmc': -180, 'thumb_abd': 180}, stamp=now), now)
        assert bridge.feedback['index_pip']['held_for_thumb']
        assert serial.registers[2][46] == 0
        roots = bridge.fixed_roots
        assert roots == path.targets(bridge.root_progress)
        for joint, target in roots.items():
            mapping = bridge.mappings[joint]
            assert (round(mapping.start + mapping.offset(bridge.targets[joint])) % 4096) == target
            hand.motor_client._pos[mapping.motor] = target * RAD_PER_COUNT
            bridge.controllers[joint].halt()
        bridge.targets['index_pip'] = 107
        bridge.last_time = monotonic()
        bridge.step(frame(settings))
        assert bridge.roots_ready
        assert not bridge.feedback['index_pip']['held_for_thumb']
        assert serial.registers[2][46] != 0
        stored = json.loads(pose_path(hand).read_text())
        stored['poses'][settings['thumb_root_hold']['pose_ids'][0]]['motors']['14']['position_counts'] += 8
        pose_path(hand).write_text(json.dumps(stored))
        bridge.last_time -= 1
        with pytest.raises(ValueError, match='changed'):
            bridge.step(frame(settings))
    finally:
        bridge.stop()


def test_independent_root_skips_only_stale_axis_and_uses_current_single_axis_samples(hand, recorded_settings):
    bridge, settings, serial, limits = install_path(hand, recorded_settings)
    path = load_root_path(hand, settings, limits)
    settings['natural_open_reference'] = settings.pop('thumb_root_hold')
    joints = ('index_pip', 'thumb_cmc', 'thumb_abd')
    sigs = {joint: signature(limits, hand.config.joint_to_motor_map[joint]) for joint in joints}
    poses = []
    for progress, angle in ((0, 10), (1, 70)):
        positions = path.targets(progress)
        positions['index_pip'] = 2800 if progress == 0 else 1900
        sample = dict(angles=dict.fromkeys(joints, angle), spreads=dict.fromkeys(joints, 1.), frames=30)
        poses.append(make_record(str(angle), sample, positions, sigs, context(hand, settings, recorded_settings)))
    stale = copy.deepcopy(poses)
    for row in stale:
        row['joints']['thumb_abd']['signature']['span'] += 1
    store = dict(version=1, enabled=True, method='pose_learning_v2', poses=stale)
    save_store(recorded_settings, store)
    _, mappings, skipped = build_mappings(hand, settings, recorded_settings)
    assert isinstance(mappings['thumb_cmc'], EndpointMapping)
    assert 'thumb_abd' in skipped and 'index_pip' in mappings
    position = sigs['thumb_cmc']['start'] + sigs['thumb_cmc']['span'] // 2
    hand.motor_client._pos[17] = (position % 4096) * RAD_PER_COUNT
    hand.motor_client._pos[2] = 2450 * RAD_PER_COUNT
    try:
        bridge.arm(hand, frame(settings))
        now = monotonic()
        bridge.last_time = now - .06
        bridge.step(frame(settings, {'index_pip': 70, 'thumb_cmc': 0}, sequence=2, stamp=now), now)
        assert bridge.root_path is None and 'thumb_abd' not in bridge.feedback
        # One 180 counts/s tick is within the 11-count motor deadband.
        # Accumulate another fresh target update before expecting motion.
        now = monotonic()
        bridge.last_time = now - .06
        bridge.step(frame(settings, {'index_pip': 70, 'thumb_cmc': 0}, sequence=3, stamp=now), now)
        assert bridge.feedback['index_pip']['moving']
        assert not any(mid == 14 for mid, _, _ in serial.writes)
    finally:
        bridge.stop()
    store['poses'] += poses
    save_store(recorded_settings, store)
    _, mappings, skipped = build_mappings(hand, settings, recorded_settings)
    assert isinstance(mappings['thumb_abd'], DemonstrationMapping)
    assert 'thumb_abd' not in skipped


def test_thumb_spread_pair_controls_only_axis_14(hand, recorded_settings):
    _, settings, serial, limits = install_path(hand, recorded_settings)
    settings.pop('thumb_root_hold')
    joint = 'thumb_abd'
    sig = signature(limits, 14)
    profile = context(hand, settings, recorded_settings)
    for slot, angle, fraction in (('thumb_spread_near', 12, .3), ('thumb_spread_far', 45, .7)):
        position = (sig['start'] + round(sig['span'] * fraction)) % 4096
        record = make_record(slot, {'angles': {joint: angle}}, {joint: position}, {joint: sig}, profile)
        save_sample(recorded_settings, slot, record)
    _, mappings, skipped = build_mappings(hand, settings, recorded_settings)
    assert isinstance(mappings[joint], DemonstrationMapping)
    assert mappings[joint].offset(12) == pytest.approx(round(sig['span'] * .3))
    assert 'index_pip' in mappings and joint not in skipped
    assert not serial.writes


@pytest.mark.parametrize('method', ['pose_learning_v1', 'pose_learning_v2'])
def test_learned_follow_and_root_path_together_send_motor_commands(hand, recorded_settings, method):
    bridge, settings, serial, limits = install_path(hand, recorded_settings)
    path = load_root_path(hand, settings, limits)
    joints = ('index_pip', 'thumb_cmc', 'thumb_abd')
    sigs = {j: signature(limits, hand.config.joint_to_motor_map[j]) for j in joints}
    poses = []
    for progress, angle in ((0, 10), (1, 70)):
        positions = path.targets(progress)
        positions['index_pip'] = 2800 if progress == 0 else 1900
        sample = dict(angles=dict.fromkeys(joints, angle), spreads=dict.fromkeys(joints, 1.), frames=30)
        poses.append(make_record(str(angle), sample, positions, sigs, context(hand, settings, recorded_settings)))
    save_store(recorded_settings, dict(version=1, enabled=True, method=method, poses=poses))
    # Place roots on the allowed path, and the finger away from its visual target.
    for joint, position in path.targets(0).items():
        hand.motor_client._pos[hand.config.joint_to_motor_map[joint]] = position * RAD_PER_COUNT
    hand.motor_client._pos[2] = 2400 * RAD_PER_COUNT
    try:
        bridge.arm(hand, frame(settings))
        model = bridge.mappings['index_pip'].model
        # Controller overrides must not replace learned samples in the regressor.
        assert all(isinstance(m, LearnedMapping) for m in model.mappings.values())
        assert bridge.mappings is not model.mappings
        bridge.prepare_tracking(lambda: (frame(settings), 'test'), lambda: False)
        for i in range(1, 5):
            now = monotonic()
            bridge.last_time = now - .06
            bridge.step(frame(settings, dict.fromkeys(joints, 70), sequence=i, stamp=now), now)
        assert bridge.roots_ready
        assert bridge.feedback['index_pip']['moving']
        assert serial.registers[2][46] != 0
        assert bridge.fixed_roots == path.targets(bridge.root_progress)
        assert set(bridge.feedback) == set(joints)
    finally:
        bridge.stop()
