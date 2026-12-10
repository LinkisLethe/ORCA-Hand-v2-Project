"""Continuous skeletal control with learned residuals from paired demonstrations.

All output is clamped to confirmed encoder travel; gesture names are irrelevant.
Version 1 stores retain prototype interpolation until explicitly migrated to v2.
"""
import math

import numpy as np

from ..legacy_control import LegacyLimits


METHOD = 'pose_learning_v2'
DEGREES_PER_COUNT = 360.0 / 4096


class PoseRegressor:
    def __init__(self, features, samples, spreads):
        self.features = tuple(features)
        self.samples = np.asarray(samples, dtype=float)
        if not np.isfinite(self.samples).all():
            raise ValueError('Demonstration contains invalid visual angles')
        # Do not amplify almost-constant angles or observed tracking noise.
        self.scale = np.maximum(np.ptp(self.samples, axis=0),
                                np.maximum(15.0, 2 * np.median(spreads, axis=0)))
        self.mappings = {}
        self.baselines = {}
        self.response = {}

    def distances(self, angles):
        values = np.array([angles[j] for j in self.features], dtype=float)
        if not np.isfinite(values).all():
            raise ValueError('Invalid visual angles')
        return np.mean(((self.samples - values) / self.scale) ** 2, axis=1)

    @staticmethod
    def interpolate(distances, offsets):
        # Relative weights avoid overflow for distant inputs; exact duplicate
        # visual poses share weight rather than choosing a conflicting record.
        distances = np.maximum(distances, 1e-6)
        weights = (distances.min() / distances) ** 2
        return float(np.dot(weights / weights.sum(), offsets))

    def predict(self, angles):
        distances = self.distances(angles)
        result = {}
        for joint, mapping in self.mappings.items():
            offsets = mapping.offsets
            base = self.baselines.get(joint)
            if base is not None:
                slope, intercept = base
                column = self.features.index(joint)
                offsets = offsets - (self.samples[mapping.indices, column] * slope + intercept)
            value = self.interpolate(distances[mapping.indices], offsets)
            if base is not None:
                value += angles[joint] * slope + intercept
            if joint in self.response:
                gain, anchor = self.response[joint]
                value = anchor + gain * (value - anchor)
            result[joint] = min(mapping.span - mapping.margin, max(mapping.margin, value))
        return result

    def targets(self, angles):
        return {j: offset * DEGREES_PER_COUNT for j, offset in self.predict(angles).items()}

    def report(self, poses):
        training, held_out = [], []
        for i, sample in enumerate(self.samples):
            distances = self.distances(dict(zip(self.features, sample)))
            prediction = self.predict(dict(zip(self.features, sample)))
            for joint, mapping in self.mappings.items():
                own = np.flatnonzero(mapping.indices == i)
                if not len(own):
                    continue
                expected = mapping.offsets[own[0]]
                training.append(abs(prediction[joint] - expected))
                other = mapping.indices != i
                held_out.append(abs(self.interpolate(distances[mapping.indices[other]],
                                                       mapping.offsets[other]) - expected))
        return dict(method=METHOD, poses=[p['name'] for p in poses],
                    pose_count=len(poses), joint_count=len(self.mappings),
                    features=list(self.features), feature_scale_deg=self.scale.tolist(),
                    training_mae_counts=float(np.mean(training)),
                    prototype_leave_one_out_mae_counts=float(np.mean(held_out)),
                    note='Training error measures demonstration reconstruction only. Prototype leave-one-out error measures the original interpolation method, not generalization or physical accuracy of the corrected model.')


class LearnedMapping:
    """Controller coordinates are unwrapped servo degrees, not camera angles."""
    margin = LegacyLimits.MARGIN

    def __init__(self, sig, indices, offsets, model):
        self.motor, self.start, self.span = sig['motor'], sig['start'], sig['span']
        self.indices, self.offsets = np.array(indices), np.array(offsets, dtype=float)
        self.model = model
        self.low_deg = self.margin * DEGREES_PER_COUNT
        self.high_deg = (self.span - self.margin) * DEGREES_PER_COUNT

    def offset(self, angle):
        return min(self.span - self.margin, max(self.margin, angle / DEGREES_PER_COUNT))

    def angle(self, position):
        offset = LegacyLimits.position_offset(position, (self.start, self.span))
        return min(self.span - self.margin, max(self.margin, offset)) * DEGREES_PER_COUNT


def build_learned_mappings(hand, settings, settings_path, limits, data):
    from .demonstration import context, signature
    poses = data['poses']
    if len(poses) < 2:
        return {}, {j: 'At least two demonstrations are needed for learning; existing records are retained'
                    for j in settings['joint_mapping']}
    if any(p.get('context') != context(hand, settings, settings_path) for p in poses):
        raise ValueError('Hand shape, joint configuration, or vision backend changed. Record demonstrations again')
    features = sorted(set(settings['joint_mapping']).intersection(
        *(set(p['visual']['angles']) for p in poses)))
    if not features:
        raise ValueError('Demonstrations have no shared visual angles')
    samples = [[p['visual']['angles'][j] for j in features] for p in poses]
    spreads = [[p['visual'].get('spreads', {}).get(j, 0.0) for j in features] for p in poses]
    if any(isinstance(v, bool) or not isinstance(v, (int, float)) or not math.isfinite(v)
           for row in samples + spreads for v in row) or np.min(spreads) < 0:
        raise ValueError('Demonstrations contain invalid visual angles or variation data')
    model = PoseRegressor(features, samples, spreads)
    skipped = {}
    for joint in settings['joint_mapping']:
        motor = hand.config.joint_to_motor_map.get(joint)
        if joint == 'wrist' or motor is None or not limits.ready(motor):
            skipped[joint] = 'Mark both limit endpoints and directions first'
            continue
        sig = signature(limits, motor)
        try:
            indices, offsets = [], []
            for i, pose in enumerate(poses):
                row = pose['joints'].get(joint)
                if row is None:
                    continue
                if row['signature'] != sig:
                    raise ValueError('Limits or directions changed. Calibrate again')
                position = LegacyLimits.clamp_position(row['position'], (sig['start'], sig['span']))
                indices.append(i)
                offsets.append((position - sig['start']) % 4096)
            if len(indices) < 2:
                raise ValueError('This joint requires at least two position pairings')
            model.mappings[joint] = LearnedMapping(sig, indices, offsets, model)
            if data.get('method') == METHOD and joint in features:
                # Flexion has a confirmed anatomical direction. Keep this
                # continuous response; demonstrations learn its local residual.
                low, high = hand.config.joint_roms_dict[joint]
                if joint.endswith(('_mcp', '_pip', '_dip', '_cmc')) and set(sig['endpoints']) == {'Inward', 'Outward'}:
                    slope = (sig['span'] - 2 * LegacyLimits.MARGIN) / (high - low)
                    if sig['positive'] != 'Inward':
                        slope = -slope
                    intercept = (LegacyLimits.MARGIN if slope > 0 else sig['span'] - LegacyLimits.MARGIN) - slope * low
                else:
                    # Spread direction comes from paired data, never guessed
                    # from Left/Right labels. Ridge regularization limits jitter.
                    x = model.samples[indices, features.index(joint)]
                    y = np.array(offsets, dtype=float)
                    dx = x - x.mean()
                    slope = float(np.dot(dx, y - y.mean()) / (np.dot(dx, dx) + 15.0 ** 2))
                    intercept = float(y.mean() - slope * x.mean())
                model.baselines[joint] = (slope, intercept)
        except (ValueError, KeyError, TypeError) as exc:
            skipped[joint] = str(exc)
    gains = settings.get('thumb_follow_response', {})
    if not isinstance(gains, dict) or set(gains) - {'thumb_mcp', 'thumb_dip'}:
        raise ValueError('thumb_follow_response only supports thumb_mcp and thumb_dip')
    anchors = [i for i, p in enumerate(poses) if p['name'].strip().casefold() in
               ('naturally open', 'natural open', 'nature open')]
    for joint, gain in gains.items():
        if isinstance(gain, bool) or not isinstance(gain, (int, float)) or not math.isfinite(gain) or not 1 <= gain <= 3:
            raise ValueError(f'{joint}: thumb follow response must be between 1 and 3')
        if joint not in model.mappings:
            continue
        mapping = model.mappings[joint]
        if len(anchors) != 1 or anchors[0] not in mapping.indices:
            continue
        anchor = mapping.offsets[list(mapping.indices).index(anchors[0])]
        model.response[joint] = (gain, anchor)
    # The controller may replace individual mappings (e.g. the coupled thumb
    # path). Keep the regressor's learned samples separate from those overrides.
    return dict(model.mappings), skipped
