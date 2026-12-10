"""Visual training needs stable camera observations, independently of motors."""
from types import SimpleNamespace

import numpy as np
import pytest

from orca_core.vision.gesture_learning import GestureSampler
from orca_core.vision.gestures import classify, load_samples, save_samples
from tests.test_gestures import hand


SETTINGS = dict(frame_timeout_s=0.5, min_confidence=0.8)


def frame(sequence, timestamp, world=None, /, **changes):
    # No targets or RGB attributes: learning must not depend on robot angles
    # or save camera pictures.
    value = dict(sequence=sequence, timestamp=timestamp, side='Right', confidence=0.99,
                 world_landmarks=hand((0, 1, 2)) if world is None else world)
    value.update(changes)
    return SimpleNamespace(**value)


def capture(sampler, shapes=None):
    result = None
    for index in range(31):
        stamp = sampler.started + index / 10
        result = sampler.add(frame(index, stamp, None if shapes is None else shapes[index]), stamp)
    return result


def test_stable_capture_roundtrips_and_recognizes_custom_shape(tmp_path):
    sampler = GestureSampler(SETTINGS, 10.0, ' Three ')
    rng = np.random.default_rng(2026)
    shape = hand((0, 1, 2))
    shapes = [shape + rng.normal(scale=0.001, size=shape.shape) for _ in range(31)]
    sample = capture(sampler, shapes)
    assert sample['name'] == 'Three' and sample['side'] == 'Right'
    assert len(sampler.frames) == 31
    assert set(sample) == {'name', 'side', 'features'}
    settings = tmp_path / 'vision.json'
    save_samples(settings, [sample])
    match = classify(shape * 0.07 + [1, 2, 3], samples=load_samples(settings))
    assert match.label == 'Three' and match.source == 'learned'


def test_duplicates_and_replayed_timestamps_cannot_complete_capture():
    sampler = GestureSampler(SETTINGS, 0, 'Rock')
    for index in range(30):
        sampler.add(frame(index, index / 10), index / 10)
    assert sampler.add(frame(29, 2.9), 3.0) is None
    assert sampler.add(frame(30, 2.9), 3.0) is None
    assert len(sampler.frames) == 30
    assert sampler.add(frame(30, 3.0), 3.0)['name'] == 'Rock'


def test_frames_before_capture_start_are_ignored():
    sampler = GestureSampler(SETTINGS, 10.0, 'Three')
    assert sampler.add(frame(99, 9.9), 10.0) is None
    assert sampler.frames == []
    assert capture(sampler)['name'] == 'Three'


@pytest.mark.parametrize('changes', [
    {'side': 'Left'}, {'confidence': 0.7}, {'confidence': float('nan')},
    {'world_landmarks': None}, {'timestamp': -1.0}, {'timestamp': 0.1},
    {'timestamp': float('nan')}, {'sequence': True},
    {'world_landmarks': np.zeros((21, 3))},
])
def test_invalid_frame_rejects_capture(changes):
    sampler = GestureSampler(SETTINGS, 0, 'Three')
    with pytest.raises(ValueError):
        sampler.add(frame(1, 0, **changes), 0)


def test_no_hand_and_interrupted_stream_reject_capture():
    sampler = GestureSampler(SETTINGS, 0, 'Three')
    with pytest.raises(ValueError):
        sampler.add(None, 0)
    sampler.add(frame(0, 0), 0)
    with pytest.raises(ValueError, match='frame stream interrupted'):
        sampler.add(frame(1, 1), 1)


def test_many_polls_of_one_frame_do_not_supply_training_observations():
    sampler = GestureSampler(SETTINGS, 0, 'Three')
    for index in range(8):
        stamp = index * 0.4
        one = frame(index, stamp)
        for _ in range(20):
            assert sampler.add(one, stamp) is None
    with pytest.raises(ValueError, match='Not enough valid frames'):
        sampler.add(frame(8, 3.0), 3.0)


def test_fast_burst_at_end_does_not_cover_enough_capture_time():
    sampler = GestureSampler(SETTINGS, 0, 'Three')
    for index in range(20):
        stamp = 2.5 + index * 0.02
        sampler.add(frame(index, stamp), stamp)
    with pytest.raises(ValueError, match='Not enough valid frames'):
        sampler.add(frame(20, 3.0), 3.0)


def test_changing_between_gestures_cannot_train_a_blended_template():
    sampler = GestureSampler(SETTINGS, 0, 'Three')
    shapes = [hand((0, 1, 2)) if index < 16 else hand() for index in range(31)]
    with pytest.raises(ValueError, match='Gesture changed too much'):
        capture(sampler, shapes)


def test_rigid_motion_does_not_make_a_stable_shape_unlearnable():
    sampler = GestureSampler(SETTINGS, 0, 'Three')
    shape = hand((0, 1, 2))
    shapes = []
    for index in range(31):
        angle = index / 20
        rotation = np.array([[np.cos(angle), -np.sin(angle), 0],
                             [np.sin(angle), np.cos(angle), 0], [0, 0, 1]])
        shapes.append((shape @ rotation) * (1 + index / 50) + [index / 20, 0, 0])
    sample = capture(sampler, shapes)
    assert classify(shape, samples=[sample]).label == 'Three'
