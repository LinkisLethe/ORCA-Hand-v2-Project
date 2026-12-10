"""Whole-pose learning and the existing velocity controller; simulated serial only."""
import copy

import numpy as np
import pytest

from tests.test_commissioning import hand, recorded_settings
from tests.test_legacy_vision import make_bridge, frame
from tests.test_demonstration import install_demo
from orca_core.utils.timing import monotonic
from orca_core.vision.demonstration import save_store
from orca_core.vision.legacy_follow import build_mappings
from orca_core.vision.pose_learning import PoseRegressor, LearnedMapping, METHOD, DEGREES_PER_COUNT


def model_for(samples, offsets, start=3900, span=500):
    model = PoseRegressor(('index_mcp', 'middle_mcp'), samples, np.ones_like(samples))
    model.mappings['index_mcp'] = LearnedMapping(
        dict(motor=3, start=start, span=span), list(range(len(samples))), offsets, model)
    return model


def test_whole_pose_resolves_same_joint_angle_and_interpolates_continuously():
    model = model_for([[20, 0], [20, 60]], [50, 400])
    assert model.predict(dict(index_mcp=20, middle_mcp=0))['index_mcp'] == pytest.approx(50)
    assert model.predict(dict(index_mcp=20, middle_mcp=60))['index_mcp'] == pytest.approx(400)
    assert model.predict(dict(index_mcp=20, middle_mcp=30))['index_mcp'] == pytest.approx(225)
    sweep = [model.predict(dict(index_mcp=20, middle_mcp=a))['index_mcp']
             for a in np.linspace(-60, 120, 1000)]
    assert min(sweep) >= 50 and max(sweep) <= 400
    assert max(abs(np.diff(sweep))) < 5


def test_duplicate_poses_average_conflicting_outputs_and_report_error():
    model = model_for([[20, 0], [20, 0]], [50, 400])
    assert model.predict(dict(index_mcp=20, middle_mcp=0))['index_mcp'] == 225
    report = model.report([dict(name='a'), dict(name='b')])
    assert report['training_mae_counts'] == 175
    assert report['prototype_leave_one_out_mae_counts'] == 350


def test_thumb_response_increases_motion_keeps_anchor_and_clamps_to_marked_travel():
    model = PoseRegressor(('thumb_dip', 'index_mcp'), [[0, 0], [60, 60]], [[1, 1], [1, 1]])
    for joint, motor in [('thumb_dip', 16), ('index_mcp', 3)]:
        model.mappings[joint] = LearnedMapping(dict(motor=motor, start=0, span=1000), [0, 1], [500, 700], model)
    angles = dict(thumb_dip=30, index_mcp=30)
    before = model.predict(angles)
    model.response['thumb_dip'] = (2.5, 500)
    after = model.predict(angles)
    assert after['thumb_dip'] - 500 == pytest.approx(2.5 * (before['thumb_dip'] - 500))
    assert after['index_mcp'] == before['index_mcp']
    assert model.predict(dict(thumb_dip=0, index_mcp=0))['thumb_dip'] == pytest.approx(500)
    assert model.predict(dict(thumb_dip=60, index_mcp=60))['thumb_dip'] == 980


def test_wrapped_feedback_and_unseen_pose_remain_bounded():
    model = model_for([[20, 0], [20, 60]], [35, 465])
    mapping = model.mappings['index_mcp']
    assert mapping.offset(mapping.angle(4)) == pytest.approx(200)
    assert mapping.offset(mapping.angle(3800)) == 20
    assert mapping.offset(mapping.angle(400)) == 480
    assert 20 <= model.predict(dict(index_mcp=-1000, middle_mcp=1000))['index_mcp'] <= 480
    with pytest.raises(ValueError, match='(?i)invalid'):
        model.predict(dict(index_mcp=float('nan'), middle_mcp=0))


def learned_fixture(hand, path):
    bridge, settings, serial = make_bridge(hand, path)
    data = install_demo(hand, settings, path)
    data['method'] = METHOD
    save_store(path, data)
    return bridge, settings, serial, data


def test_learned_builder_recovers_recorded_targets_without_motor_writes(hand, recorded_settings):
    bridge, settings, serial, data = learned_fixture(hand, recorded_settings)
    _, maps, skipped = build_mappings(hand, settings, recorded_settings)
    model = maps['index_pip'].model
    assert set(maps) == {'index_pip'}
    for pose in data['poses']:
        offset = model.predict(pose['visual']['angles'])['index_pip']
        assert (maps['index_pip'].start + offset) % 4096 == pytest.approx(pose['joints']['index_pip']['position'])
    assert not serial.writes
    data['poses'][0]['joints']['index_pip']['signature']['span'] += 1
    save_store(recorded_settings, data)
    _, maps, skipped = build_mappings(hand, settings, recorded_settings)
    assert not maps and 'Calibrate again' in skipped['index_pip']


def test_follow_consumes_learned_targets_with_slew_limit_and_stops_on_edit(hand, recorded_settings):
    bridge, settings, serial, data = learned_fixture(hand, recorded_settings)
    try:
        bridge.arm(hand, frame(settings, {'index_pip': 70}))
        assert not serial.writes
        mapping = bridge.mappings['index_pip']
        wanted = mapping.model.targets({'index_pip': 70})['index_pip']
        bridge.targets['index_pip'] = wanted + 10
        before = bridge.targets['index_pip']
        now = monotonic()
        bridge.last_time = now - .06
        bridge.step(frame(settings, {'index_pip': 70}, stamp=now), now)
        after = bridge.targets['index_pip']
        assert wanted <= after < before
        assert mapping.offset(before) - mapping.offset(after) <= bridge.motor_speed * .06 + 1e-8
        data['poses'][0]['joints']['index_pip']['position'] += 20
        save_store(recorded_settings, data)
        now = monotonic()
        bridge.last_time = now - .06
        with pytest.raises(ValueError, match='changed'):
            bridge.step(frame(settings, sequence=3, stamp=now), now)
    finally:
        bridge.stop()


def test_new_demonstration_is_used_on_next_build_and_invalid_data_rejected(hand, recorded_settings):
    _, settings, _, data = learned_fixture(hand, recorded_settings)
    extra = copy.deepcopy(data['poses'][0])
    extra['visual']['angles']['index_pip'] = 40
    extra['joints']['index_pip']['position'] = 2300
    data['poses'].append(extra)
    save_store(recorded_settings, data)
    _, maps, _ = build_mappings(hand, settings, recorded_settings)
    mapping = maps['index_pip']
    assert (mapping.start + mapping.model.predict({'index_pip': 40})['index_pip']) % 4096 == pytest.approx(2300)
    extra['visual']['angles']['index_pip'] = True
    save_store(recorded_settings, data)
    with pytest.raises(ValueError, match='(?i)invalid'):
        build_mappings(hand, settings, recorded_settings)


def test_unrecorded_angles_move_continuously_beyond_pose_library_within_limits(hand, recorded_settings):
    _, settings, _, data = learned_fixture(hand, recorded_settings)
    _, maps, _ = build_mappings(hand, settings, recorded_settings)
    mapping = maps['index_pip']
    model = mapping.model
    at_pose = model.predict({'index_pip': 70})['index_pip']
    unrecorded = model.predict({'index_pip': 80})['index_pip']
    # A novel unlabeled skeleton must not be held at the nearest demonstration.
    assert abs(unrecorded - at_pose) > 11
    assert mapping.margin <= unrecorded <= mapping.span - mapping.margin
    for angle in (-180, 180):
        value = model.predict({'index_pip': angle})['index_pip']
        assert mapping.margin <= value <= mapping.span - mapping.margin
    for pose in data['poses']:
        value = model.predict(pose['visual']['angles'])['index_pip']
        assert (mapping.start + value) % 4096 == pytest.approx(pose['joints']['index_pip']['position'])
