"""Paired visual demonstrations; acquisition only reads the motor bus."""
from datetime import datetime, timezone
import json
import math
from pathlib import Path
import time
import uuid

import numpy as np

from ..commissioning import write_json_atomic
from ..legacy_control import LegacyLimits, bus_for


def store_path(settings_path):
    return Path(settings_path).with_name('vision_demonstrations.json')


def load_store(settings_path):
    path = store_path(settings_path)
    if not path.exists():
        return {'version': 1, 'enabled': False, 'poses': []}
    data = json.loads(path.read_text(encoding='utf-8'))
    if (not isinstance(data, dict) or data.get('version') != 1
            or type(data.get('enabled')) is not bool or not isinstance(data.get('poses'), list)):
        raise ValueError('Invalid demonstration calibration file; check vision_demonstrations.json')
    return data


def save_store(settings_path, data):
    write_json_atomic(store_path(settings_path), data)


def context(hand, settings, settings_path):
    upstream = Path(settings_path).with_name('upstream_teleop.json')
    upstream_config = (json.loads(upstream.read_text(encoding='utf-8'))
                       if settings.get('source') == 'upstream' and upstream.exists() else None)
    if upstream_config is not None:
        # Display-only classification does not alter angle/motor calibration.
        upstream_config.pop('gesture_model_path', None)
    value = dict(side=hand.config.type, motors=hand.config.joint_to_motor_map,
                source=settings.get('source', 'local'), mapping=settings['joint_mapping'],
                upstream=upstream_config)
    return json.loads(json.dumps(value, allow_nan=False))


def signature(limits, motor):
    start, span = limits.arc_for(motor, limits.directions)
    return dict(motor=motor, start=start, span=span, endpoints=limits.endpoints[motor],
                positive=limits.directions[motor])


def ready_signatures(hand, settings, settings_path):
    limits = LegacyLimits(hand, settings_path)
    return {joint: signature(limits, motor)
            for joint, motor in hand.config.joint_to_motor_map.items()
            if joint != 'wrist' and joint in settings['joint_mapping'] and limits.ready(motor)}


class PoseSampler:
    """Three seconds of unique, fresh, confident frames, never repeated UI polls."""
    duration = 3.0
    min_frames = 15
    # Quality hints only. The operator decides whether to keep the capture.
    spread_hint_deg = 10.0
    drift_hint_deg = 4.0

    def __init__(self, settings, now, measure=None):
        self.settings, self.started = settings, now
        self.frames, self.sequences = [], set()
        self.measure = measure

    def add(self, frame, now):
        if (frame is None or frame.targets is None or frame.side.lower() != 'right'
                or not 0 <= now - frame.timestamp <= self.settings['frame_timeout_s']
                or frame.confidence < self.settings['min_confidence']):
            raise ValueError('Capture cancelled: right hand lost, low confidence, or stale frame. Capture again')
        values = (self.measure(frame) if self.measure is not None
                  else {j: frame.targets[j] for j in self.settings['joint_mapping']})
        if not values or any(isinstance(v, bool) or not isinstance(v, (int, float)) or not math.isfinite(v)
                             for v in values.values()):
            raise ValueError('Capture cancelled: invalid visual angles')
        if frame.timestamp >= self.started and frame.sequence not in self.sequences:
            self.sequences.add(frame.sequence)
            self.frames.append((frame.timestamp, values))
        if now - self.started < self.duration:
            return None
        if len(self.frames) < self.min_frames or self.frames[-1][0] - self.frames[0][0] < 2.0:
            raise ValueError('Not enough valid frames. Capture again with at least 15 frames spanning 2 seconds.')
        # Time bins provide diagnostics only; uneven frame rates do not reject
        # an otherwise valid capture.
        bins = [[], [], []]
        for stamp, row in self.frames:
            index = min(2, int((stamp - self.started) / (self.duration / 3)))
            bins[index].append(row)
        medians, spreads, drifts = {}, {}, {}
        for joint in self.frames[0][1]:
            values = [row[joint] for _, row in self.frames]
            medians[joint] = float(np.median(values))
            spreads[joint] = float(np.percentile(values, 95) - np.percentile(values, 5))
            centers = [float(np.median([row[joint] for row in rows])) for rows in bins if rows]
            drifts[joint] = max(centers) - min(centers)
        noisy = [j for j in spreads if spreads[j] > self.spread_hint_deg
                 or drifts[j] > self.drift_hint_deg]
        return dict(angles=medians, spreads=spreads, drifts=drifts,
                    noisy_joints=noisy, frames=len(self.frames))


def read_pose(hand, settings, settings_path, expected_signatures):
    """Read twice while stationary, without torque, mode or motion writes."""
    if not hand.is_connected() or hand.motor_client.motor_type != 'sts3215':
        raise ValueError('Connect the STS3215 hand first')
    if ready_signatures(hand, settings, settings_path) != expected_signatures:
        raise ValueError('Endpoints or directions changed. Capture the visual pose again')
    with hand.motor_client._bus_lock:
        bus = bus_for(hand, 'capture_visual_pose')
        samples = []
        for attempt in range(2):
            row = {}
            for joint, sig in expected_signatures.items():
                pos = bus.read_position(sig['motor'])
                if type(pos) is not int or not 0 <= pos < 4096:
                    raise ValueError(f'{joint}: Invalid position feedback')
                row[joint] = pos
            samples.append(row)
            if attempt == 0:
                time.sleep(0.12)
        for joint in expected_signatures:
            delta = (samples[1][joint] - samples[0][joint] + 2048) % 4096 - 2048
            if abs(delta) > 10:
                raise ValueError(f'{joint}: The hand is still moving. Wait until it stops and read again')
    if not hand.is_connected() or ready_signatures(hand, settings, settings_path) != expected_signatures:
        raise ValueError('Connection or limit records changed. Capture again')
    return samples[-1]


def make_record(name, sample, positions, signatures, profile_context):
    if not name.strip():
        raise ValueError('Enter a pose name')
    return dict(id=uuid.uuid4().hex, name=name.strip(),
                created_at=datetime.now(timezone.utc).isoformat(), context=profile_context,
                visual=sample, joints={j: dict(position=LegacyLimits.clamp_position(
                    pos, (signatures[j]['start'], signatures[j]['span'])),
                    observed_position=pos, signature=signatures[j])
                                       for j, pos in positions.items()})


class DemonstrationMapping:
    """Monotonic interpolation in an unwrapped, endpoint-bounded encoder arc."""
    margin = LegacyLimits.MARGIN

    def __init__(self, sig, pairs, *, min_span_deg=5.0):
        self.motor, self.start, self.span = sig['motor'], sig['start'], sig['span']
        if len(pairs) < 2:
            raise ValueError('At least two pose records are required')
        pairs = sorted(pairs)
        grouped = []
        for angle, position in pairs:
            if (isinstance(angle, bool) or not isinstance(angle, (int, float))
                    or not math.isfinite(angle) or type(position) is not int or not 0 <= position < 4096):
                raise ValueError('Demonstration data contains invalid angles or positions')
            position = LegacyLimits.clamp_position(position, (self.start, self.span))
            offset = (position - self.start) % 4096
            if grouped and angle - grouped[-1][0][0] < 3.0:
                grouped[-1].append((angle, offset))
            else:
                grouped.append([(angle, offset)])
        points = []
        for group in grouped:
            if max(p for _, p in group) - min(p for _, p in group) > 20:
                raise ValueError('Similar visual gestures have conflicting motor positions. Delete the conflicting poses and record them again.')
            points.append((float(np.median([a for a, _ in group])),
                           float(np.median([p for _, p in group]))))
        if len(points) < 2 or points[-1][0] - points[0][0] < min_span_deg:
            raise ValueError(f'Visual angle change is less than {min_span_deg:g} degrees; excluded from following')
        self.angles, self.offsets = np.array(points).T
        differences = np.diff(self.offsets)
        if not (np.all(differences > 10) or np.all(differences < -10)):
            raise ValueError('Motor travel is insufficient or mapping directions conflict; excluded from following')
        self.high_is_positive = bool(differences[0] > 0)
        self.low_deg, self.high_deg = float(self.angles[0]), float(self.angles[-1])

    def offset(self, angle):
        return float(np.interp(angle, self.angles, self.offsets))

    def angle(self, position):
        offset = LegacyLimits.position_offset(position, (self.start, self.span))
        x, y = (self.offsets, self.angles) if self.high_is_positive else (self.offsets[::-1], self.angles[::-1])
        return float(np.interp(offset, x, y))


def build_demo_mappings(hand, settings, settings_path, limits, data=None):
    data = load_store(settings_path) if data is None else data
    if data.get('method') in ('pose_learning_v1', 'pose_learning_v2'):
        from .pose_learning import build_learned_mappings
        return build_learned_mappings(hand, settings, settings_path, limits, data)
    if data.get('method') not in (None, 'monotonic'):
        raise ValueError('Unknown demonstration learning method. Check the configuration')
    current = context(hand, settings, settings_path)
    if any(pose.get('context') != current for pose in data['poses']):
        raise ValueError('Hand shape, joint configuration, or vision backend changed. Record demonstrations again')
    mappings, skipped = {}, {}
    for joint in settings['joint_mapping']:
        motor = hand.config.joint_to_motor_map.get(joint)
        if joint == 'wrist' or motor is None or not limits.ready(motor):
            skipped[joint] = 'Mark both limit endpoints and directions first'
            continue
        sig = signature(limits, motor)
        try:
            pairs = []
            for pose in data['poses']:
                row = pose['joints'].get(joint)
                if row is None:
                    continue
                if row['signature'] != sig:
                    raise ValueError('Limits or directions changed. Calibrate again')
                pairs.append((pose['visual']['angles'][joint], row['position']))
            mappings[joint] = DemonstrationMapping(sig, pairs)
        except (ValueError, KeyError, TypeError) as exc:
            skipped[joint] = str(exc)
    return mappings, skipped


def spread_overrides_from_poses(hand, settings, settings_path, names):
    """Derive five spread directions from two explicitly paired demonstrations."""
    if len(names) != 2 or names[0] == names[1]:
        raise ValueError('Choose two different closed-spread and open-spread poses')
    data = load_store(settings_path)
    selected = []
    for name in names:
        matches = [pose for pose in data['poses'] if pose['name'] == name]
        if len(matches) != 1:
            raise ValueError(f'Pose {name} does not exist or its name is duplicated')
        selected.append(matches[0])
    limits = LegacyLimits(hand, settings_path)
    maps, skipped = build_demo_mappings(hand, settings, settings_path, limits,
                                      dict(data, poses=selected, method='monotonic'))
    joints = ('index_abd', 'middle_abd', 'ring_abd', 'pinky_abd', 'thumb_abd')
    missing = {j: skipped.get(j, 'The vision backend does not provide this joint') for j in joints if j not in maps}
    if missing:
        raise ValueError('Spread calibration is incomplete: ' + '; '.join(f'{j}: {reason}' for j, reason in missing.items()))
    result = {}
    for joint in joints:
        mapping = maps[joint]
        positive = limits.directions[mapping.motor]
        direction = positive if mapping.high_is_positive else next(
            label for label in limits.endpoints[mapping.motor] if label != positive)
        result[joint] = dict(min_deg=mapping.low_deg, max_deg=mapping.high_deg,
                             direction_at_max=direction)
    return result
