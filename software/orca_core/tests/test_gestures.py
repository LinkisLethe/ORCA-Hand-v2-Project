"""Synthetic articulated hands exercise geometry without a camera or motors."""
import json

import numpy as np
import pytest

from orca_core.vision.gestures import (
    FEATURE_COUNT, GestureMatch, GestureStabilizer, canonical_name, classify,
    extract_features, load_samples, save_samples, store_path,
)


def hand(straight=(), *, thumb=False, spread=False):
    p = np.zeros((21, 3), dtype=float)
    p[1:5] = ([[-0.4, 0.3, 0], [-0.7, 0.55, 0], [-1, 0.8, 0], [-1.3, 1.05, 0]]
              if thumb else [[-0.4, 0.3, 0], [-0.6, 0.6, 0], [-0.45, 0.8, 0], [-0.2, 0.85, 0]])
    for finger, base in enumerate((5, 9, 13, 17)):
        p[base] = ((-0.4, 0.9, 0), (0, 1, 0), (0.35, 0.9, 0), (0.65, 0.75, 0))[finger]
        if finger in straight:
            direction = np.array(((-0.35 if finger == 0 else 0.35) if spread and finger < 2 else 0, 1, 0), dtype=float)
            direction /= np.linalg.norm(direction)
            directions = [direction] * 3
        else:
            directions = [np.array(v) / np.linalg.norm(v) for v in ((0, 1, 0), (0, 0.1, -1), (0, -1, -0.3))]
        for offset, (length, direction) in enumerate(zip((0.45, 0.32, 0.25), directions), 1):
            p[base + offset] = p[base + offset - 1] + length * direction
    return p


def image_points(p):
    # Rotate the thumb's northwest direction to vertically upwards on screen.
    angle = np.radians(-50)
    rotation = np.array([[np.cos(angle), -np.sin(angle)], [np.sin(angle), np.cos(angle)]])
    image = p[:, :2] @ rotation.T
    image[:, 1] *= -1
    return image


@pytest.mark.parametrize(('shape', 'name'), [
    (hand(), 'Rock'),
    (hand((0, 1, 2, 3), thumb=True), 'Paper'),
    (hand((0, 1), spread=True), 'Scissors'),
    (hand((0,)), 'Point'),
])
def test_builtin_articulated_shapes(shape, name):
    match = classify(shape)
    assert match.label == name
    assert match.source == 'rule'
    assert 0 <= match.similarity <= 1


def test_thumb_up_requires_screen_direction_even_for_learned_example():
    p = hand(thumb=True)
    image = image_points(p)
    sample = dict(name='thumb up', features=extract_features(p), side='Right')
    assert classify(p, image).label == 'Thumb Up'
    assert classify(p, image, [sample]).source == 'learned'
    assert classify(p) is None
    assert classify(p, -image) is None
    assert classify(p, -image, [sample]) is None


def test_ok_requires_thumb_index_contact_and_three_extended_fingers():
    p = hand((1, 2, 3))
    p[4] = p[8] + [0.03, 0, 0]
    assert classify(p).label == 'OK'
    p[4] += [0.5, 0, 0]
    assert classify(p) is None


def test_partial_and_parallel_fingers_are_not_forced_into_a_class():
    assert classify(hand((0, 1))) is None  # Two fingers but no V spread.
    assert classify(hand((0, 1, 2))) is None


def test_features_are_rigid_transform_and_scale_invariant():
    p = hand((0, 1), spread=True)
    rotation, _ = np.linalg.qr(np.random.default_rng(123).normal(size=(3, 3)))
    transformed = 7.5 * p @ rotation + [12, -19, 0.3]
    assert len(extract_features(p)) == FEATURE_COUNT
    assert np.allclose(extract_features(p), extract_features(transformed), atol=1e-7)
    assert classify(transformed).label == 'Scissors'
    assert classify(p * [-1, 1, 1]).label == 'Scissors'


@pytest.mark.parametrize('bad', [None, [], np.zeros((21, 3)), np.zeros((20, 3)), np.full((21, 3), np.nan)])
def test_invalid_geometry_never_produces_a_label(bad):
    assert classify(bad) is None
    with pytest.raises((ValueError, TypeError)):
        extract_features(bad)


def test_learning_matches_shape_and_rejects_conflicting_names():
    p = hand((0, 1, 2))
    sample = dict(name='Three', side='Right', features=extract_features(p))
    assert classify(p) is None
    match = classify(2 * p + [1, 3, 5], samples=[sample])
    assert match.label == 'Three' and match.source == 'learned'
    assert match.similarity == pytest.approx(1)
    assert classify(p, samples=[sample, dict(sample, name='Other')]) is None
    # Duplicate exemplars for the same label are not competing classes.
    assert classify(p, samples=[sample, dict(sample, name='three')]).label.casefold() == 'three'
    assert classify(hand(), samples=[sample]).label == 'Rock'


def test_close_sample_is_tolerated_but_different_shape_is_not():
    p = hand((0, 1, 2))
    sample = dict(name='Three', side='Right', features=extract_features(p))
    noisy = p + np.random.default_rng(42).normal(scale=0.006, size=p.shape)
    assert classify(noisy, samples=[sample]).label == 'Three'
    assert classify(hand((0, 1)), samples=[sample]) is None


def test_sample_roundtrip_canonicalizes_names_without_touching_motor_files(tmp_path):
    settings = tmp_path / 'vision_teleop.json'
    motor_file = tmp_path / 'motor_poses.json'
    motor_file.write_text('untouched', encoding='utf-8')
    assert load_samples(settings) == []
    row = dict(name=' scissors ', side='Right', features=extract_features(hand((0, 1), spread=True)), pose_id='abc')
    save_samples(settings, [row])
    loaded = load_samples(settings)
    assert loaded[0]['name'] == 'Scissors'
    assert loaded[0]['pose_id'] == 'abc'
    assert np.allclose(loaded[0]['features'], row['features'])
    assert motor_file.read_text(encoding='utf-8') == 'untouched'
    assert not store_path(settings).with_suffix('.json.tmp').exists()


def test_invalid_sample_store_is_rejected_before_replacing_existing_file(tmp_path):
    settings = tmp_path / 'vision.json'
    row = dict(name='Rock', side='Right', features=extract_features(hand()))
    save_samples(settings, [row])
    before = store_path(settings).read_bytes()
    for bad in (dict(row, features=[0]), dict(row, side='unknown'), dict(row, name=''),
                dict(row, features=[float('nan')] * FEATURE_COUNT)):
        with pytest.raises(ValueError):
            save_samples(settings, [bad])
        assert store_path(settings).read_bytes() == before
    store_path(settings).write_text(json.dumps(dict(version=2, samples=[row])), encoding='utf-8')
    with pytest.raises(ValueError):
        load_samples(settings)


def test_temporal_filter_drops_loss_change_replay_and_large_time_gaps():
    stable = GestureStabilizer()
    rock = GestureMatch('Rock', 0.9, 'rule')
    paper = GestureMatch('Paper', 0.9, 'rule')
    assert stable.update(rock, 1) is None
    assert stable.update(rock, 1.2) is None
    assert stable.update(rock, 1.2) is None
    assert stable.update(rock, 1.3) == rock
    assert stable.update(paper, 1.4) is None
    assert stable.update(paper, 1.55) is None
    assert stable.update(paper, 1.7) == paper
    assert stable.update(None, 1.8) is None
    assert stable.update(paper, 1.9) is None
    assert stable.update(paper, 2.1) is None
    assert stable.update(paper, 2.8) is None  # A stalled camera cannot provide stability.
    stable.reset()
    assert stable.update(paper, 4) is None


def test_name_canonicalization_preserves_custom_human_labels():
    assert canonical_name('rock') == 'Rock'
    assert canonical_name(' My gesture ') == 'My gesture'
    with pytest.raises(ValueError):
        canonical_name('bad\nlabel')
