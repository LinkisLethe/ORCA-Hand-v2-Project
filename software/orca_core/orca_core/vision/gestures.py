"""Human-hand shape labels and local visual examples; never motor commands.

Similarity is a geometric fit score, not a calibrated probability. Built-in
rules deliberately leave intermediate poses unlabelled. Visual examples use
scale/rotation/translation invariant features, independently of robot angles.
"""
from dataclasses import dataclass
from itertools import combinations
import json
import math
from pathlib import Path

import numpy as np


FEATURE_COUNT = 30
BUILTIN_NAMES = ('Rock', 'Paper', 'Scissors', 'Point', 'Thumb Up', 'OK')
_BASES = (1, 5, 9, 13, 17)
_TIPS = (4, 8, 12, 16, 20)
_MATCH_DISTANCE = 0.10
_MATCH_MARGIN = 0.035


@dataclass(frozen=True)
class GestureMatch:
    label: str
    similarity: float
    source: str


def canonical_name(name):
    if not isinstance(name, str) or not name.strip() or len(name.strip()) > 60:
        raise ValueError('Gesture names must contain 1 to 60 characters')
    name = name.strip()
    if any(ord(char) < 32 for char in name):
        raise ValueError('Gesture names cannot contain control characters')
    return next((item for item in BUILTIN_NAMES if item.casefold() == name.casefold()), name)


def _geometry(world):
    p = np.asarray(world, dtype=float)
    if p.shape != (21, 3) or not np.isfinite(p).all():
        raise ValueError('21 valid three-dimensional hand landmarks are required')
    scale = (np.linalg.norm(p[9] - p[0]) + np.linalg.norm(p[5] - p[17])) / 2
    if scale < 1e-8:
        raise ValueError('Palm landmarks overlap; recognition unavailable')
    p = (p - p[0]) / scale
    bends, reaches = [], []
    for base in _BASES:
        bones = np.diff(p[base:base + 4], axis=0)
        lengths = np.linalg.norm(bones, axis=1)
        if np.any(lengths < 1e-5):
            raise ValueError('Finger landmarks overlap; recognition unavailable')
        directions = bones / lengths[:, None]
        bends.append(np.degrees(np.arccos(np.clip(np.sum(directions[:-1] * directions[1:], axis=1), -1, 1))))
        reaches.append(np.linalg.norm(p[base + 3] - p[base]) / sum(lengths))
    return p, np.asarray(bends), np.asarray(reaches)


def extract_features(world):
    """Return 30 dimensionless shape features (version 1)."""
    p, bends, reaches = _geometry(world)
    return tuple(float(value) for value in (
        list(bends.flatten() / 180) + list(reaches)
        + [np.linalg.norm(p[tip]) for tip in _TIPS]
        + [np.linalg.norm(p[a] - p[b]) for a, b in combinations(_TIPS, 2)]))


def _upright(image_landmarks):
    if image_landmarks is None:
        return False
    image = np.asarray(image_landmarks, dtype=float)
    if image.shape not in ((21, 2), (21, 3)) or not np.isfinite(image).all():
        return False
    image = image[:, :2]
    scale = np.linalg.norm(image[9] - image[0])
    dx, dy = image[4] - image[2]
    # Image y increases downwards. Require an unmistakably upright thumb.
    return bool(scale > 1e-8 and -dy > 0.35 * scale
                and -dy > 1.2 * abs(dx) and image[4, 1] < image[0, 1])


def _rule(p, bends, reaches, image_landmarks, *, paper_thumb_optional=False):
    straight, curled = [], []
    for index, base in enumerate(_BASES[1:], 1):
        straight.append(bool(bends[index, 0] < 28 and bends[index, 1] < 35
                             and reaches[index] > 0.88
                             and np.linalg.norm(p[base + 3]) > np.linalg.norm(p[base + 1]) + 0.18))
        curled.append(bool(sum(bends[index]) > 85 and reaches[index] < 0.82))
    thumb_extended = (sum(bends[0]) < 50 and reaches[0] > 0.85
                      and np.linalg.norm(p[4] - p[5]) > 0.65
                      and np.linalg.norm(p[4] - p[9]) > 0.9)
    pinch = np.linalg.norm(p[4] - p[8]) < 0.28
    # Evaluate OK before open-hand rules; a true ring requires a bent index.
    if pinch and bends[1, 0] > 35 and all(straight[1:]):
        return GestureMatch('OK', 0.90, 'rule')
    if all(curled):
        if thumb_extended:
            return GestureMatch('Thumb Up', 0.90, 'rule') if _upright(image_landmarks) else None
        return GestureMatch('Rock', 0.90, 'rule')
    if all(straight) and (thumb_extended or paper_thumb_optional) and not pinch:
        return GestureMatch('Paper', 0.90, 'rule')
    if straight[0] and straight[1] and curled[2] and curled[3] and not thumb_extended:
        # V shape: parallel fingers held tightly together remain unlabelled.
        first, second = p[8] - p[5], p[12] - p[9]
        spread = math.degrees(math.acos(float(np.clip(np.dot(first, second)
                                      / (np.linalg.norm(first) * np.linalg.norm(second)), -1, 1))))
        if spread > 12:
            return GestureMatch('Scissors', 0.90, 'rule')
    if straight[0] and all(curled[1:]) and not thumb_extended:
        return GestureMatch('Point', 0.90, 'rule')
    return None


def classify(world, image_landmarks=None, samples=(), *, paper_thumb_optional=False):
    """Classify a single human hand; caller filters examples by handedness.

    Nearby examples with conflicting names suppress the result. Unknown shapes
    do not snap to a distant sample. Upright direction is additionally required
    for any result named Thumb Up, including learned examples.
    """
    try:
        p, bends, reaches = _geometry(world)
        features = np.asarray(extract_features(world))
    except (ValueError, TypeError, OverflowError):
        return None
    distances = {}
    for sample in samples:
        try:
            name = canonical_name(sample['name'])
            example = np.asarray(sample['features'], dtype=float)
            if example.shape != (FEATURE_COUNT,) or not np.isfinite(example).all():
                continue
        except (KeyError, ValueError, TypeError):
            continue
        distance = float(np.sqrt(np.mean((features - example) ** 2)))
        key = name.casefold()
        if key not in distances or distance < distances[key][0]:
            distances[key] = (distance, name)
    ranked = sorted(distances.values())
    if ranked and ranked[0][0] <= _MATCH_DISTANCE:
        if len(ranked) > 1 and ranked[1][0] - ranked[0][0] < _MATCH_MARGIN:
            return None
        distance, name = ranked[0]
        if name == 'Thumb Up' and not _upright(image_landmarks):
            return None
        return GestureMatch(name, max(0.0, 1 - distance / 0.4), 'learned')
    return _rule(p, bends, reaches, image_landmarks, paper_thumb_optional=paper_thumb_optional)


def store_path(settings_path):
    return Path(settings_path).with_name('vision_gestures.json')


def _validated_samples(samples):
    if not isinstance(samples, list) or len(samples) > 500:
        raise ValueError('Invalid gesture sample format (maximum 500 samples)')
    validated = []
    for sample in samples:
        if not isinstance(sample, dict):
            raise ValueError('Invalid gesture sample format')
        name = canonical_name(sample.get('name'))
        features = sample.get('features')
        if (not isinstance(features, (list, tuple)) or len(features) != FEATURE_COUNT
                or any(isinstance(v, bool) or not isinstance(v, (int, float))
                       or not math.isfinite(v) or not 0 <= v <= 20 for v in features)):
            raise ValueError('Invalid gesture sample features. Capture again')
        if sample.get('side') not in ('Right', 'Left'):
            raise ValueError('Gesture samples must record Left or Right hand')
        row = dict(name=name, features=[float(v) for v in features], side=sample['side'])
        if 'pose_id' in sample:
            if not isinstance(sample['pose_id'], str) or len(sample['pose_id']) > 128:
                raise ValueError('Invalid linked pose identifier')
            row['pose_id'] = sample['pose_id']
        validated.append(row)
    return validated


def load_samples(settings_path):
    path = store_path(settings_path)
    if not path.exists():
        return []
    if path.stat().st_size > 2_000_000:
        raise ValueError('Gesture sample file is too large')
    data = json.loads(path.read_text(encoding='utf-8'))
    if not isinstance(data, dict) or type(data.get('version')) is not int or data['version'] != 1:
        raise ValueError('Invalid gesture sample version')
    return _validated_samples(data.get('samples'))


def save_samples(settings_path, samples):
    # Keep this module independent of motor-control imports.
    path = store_path(settings_path)
    data = dict(version=1, samples=_validated_samples(samples))
    temporary = path.with_name(path.name + '.tmp')
    temporary.write_text(json.dumps(data, ensure_ascii=False, indent=2, allow_nan=False) + '\n', encoding='utf-8')
    temporary.replace(path)


class GestureStabilizer:
    """Require >=3 distinct timestamps spanning 250 ms; drop on loss/change."""
    def __init__(self):
        self.reset()

    def reset(self):
        self._candidate = None
        self._started = None
        self._last = None
        self._count = 0

    def update(self, match, timestamp):
        if not isinstance(timestamp, (int, float)) or not math.isfinite(timestamp):
            self.reset()
            return None
        if match is None:
            self.reset()
            return None
        if self._last is not None and timestamp <= self._last:
            return None
        if (self._candidate != match.label or self._last is None
                or timestamp - self._last > 0.5):
            self._candidate, self._started, self._count = match.label, timestamp, 0
        self._last = timestamp
        self._count += 1
        return match if self._count >= 3 and timestamp - self._started >= 0.25 else None
