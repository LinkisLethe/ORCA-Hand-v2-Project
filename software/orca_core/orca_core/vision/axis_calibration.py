"""Paired visual and encoder endpoints for the four non-thumb fingers."""
import json
from pathlib import Path

from ..commissioning import write_json_atomic
from ..legacy_control import LegacyLimits
from ..motor_poses import canonical_pose_name, capture_positions, validate_motors
from ..motion_speed import DEFAULT_ACTION_SPEED
from .demonstration import DemonstrationMapping, context, signature
from .tracking import FINGER_BASES


FLEXION_JOINTS = tuple(f'{finger}_{axis}' for finger in FINGER_BASES for axis in ('mcp', 'pip'))
SPREAD_JOINTS = tuple(f'{finger}_abd' for finger in FINGER_BASES)
MIN_SPREAD_SPAN_DEG = 3.0
THUMB_JOINTS = ('thumb_cmc', 'thumb_abd', 'thumb_mcp', 'thumb_dip')
CAPTURE_LABELS = {
    'flex_open': 'Fully extend fingers',
    'flex_closed': 'Close fingers firmly',
    'spread_open': 'Spread fingers sideways',
    'spread_closed': 'Fingers together',
}
THUMB_SPREAD_LABELS = {
    'thumb_spread_near': 'Thumb spread / Inward',
    'thumb_spread_far': 'Thumb spread / Outward',
}
VISUAL_CAPTURE_LABELS = CAPTURE_LABELS | THUMB_SPREAD_LABELS


def sample_path(settings_path):
    return Path(settings_path).with_name('vision_axis_calibration.json')


def load_samples(settings_path):
    path = sample_path(settings_path)
    if not path.is_file():
        return {}
    data = json.loads(path.read_text(encoding='utf-8'))
    if not isinstance(data, dict) or data.get('version') != 1 or not isinstance(data.get('poses'), dict):
        raise ValueError('Invalid visual axis calibration file')
    return data['poses']


def sequence_capture_slot(name):
    return {'fan_out': 'spread_open', 'fan_in': 'spread_closed'}.get(canonical_pose_name(name))


def save_sample(settings_path, slot, record):
    poses = load_samples(settings_path)
    poses[slot] = record
    write_json_atomic(sample_path(settings_path), {'version': 1, 'poses': poses})


def _sample_for_hand(hand, samples, slot):
    sample = samples.get(slot)
    if slot not in CAPTURE_LABELS or not sample:
        raise ValueError('Save this capture in Demonstration calibration first.')
    motors = hand.config.joint_to_motor_map
    hardware = sample['context']
    if hardware.get('side') != hand.config.type or hardware.get('motors') != motors:
        raise ValueError('The hand configuration for this capture changed. Capture it again.')
    return sample


def record_replay_thumb(hand, settings_path, slot, cancelled=lambda: False):
    """Read four thumb positions into a saved sample without changing its calibration pairs."""
    sample = _sample_for_hand(hand, load_samples(settings_path), slot)
    limits = LegacyLimits(hand, settings_path)
    motors = hand.config.joint_to_motor_map
    selected = {joint: motors[joint] for joint in THUMB_JOINTS}
    limits.require_ready(selected.values())
    measured = capture_positions(hand, settings_path, tuple(selected.values()))
    targets = validate_motors(hand, limits, measured)
    sample['replay_thumb'] = {
        joint: dict(position=targets[str(motor)]['position_counts'],
                    observed_position=measured[str(motor)]['position_counts'],
                    signature=signature(limits, motor))
        for joint, motor in selected.items()
    }
    if cancelled():
        return False
    save_sample(settings_path, slot, sample)
    return True


def replay_target(hand, limits, settings_path, slot):
    """Compose a replay pose from the saved axis groups and its own thumb targets."""
    samples = load_samples(settings_path)
    sample = _sample_for_hand(hand, samples, slot)
    spread = slot.startswith('spread_')
    if spread and 'flex_open' not in samples:
        raise ValueError('Save a capture with four fingers straight before replaying spread or close-spread poses.')
    flexion = _sample_for_hand(hand, samples, 'flex_open') if spread else sample
    rows = {joint: flexion['joints'].get(joint) for joint in FLEXION_JOINTS}
    if spread:
        rows.update({joint: sample['joints'].get(joint) for joint in SPREAD_JOINTS})
    else:
        saved_spread = sample.get('replay_spread', {})
        rows.update({joint: saved_spread[joint] for joint in SPREAD_JOINTS if joint in saved_spread})
    thumb = sample.get('replay_thumb', {})
    rows.update({joint: thumb[joint] for joint in THUMB_JOINTS if joint in thumb})
    motors = hand.config.joint_to_motor_map
    targets = {}
    for joint, row in rows.items():
        motor = motors.get(joint)
        if row is None or not limits.ready(motor) or row.get('signature') != signature(limits, motor):
            raise ValueError('This capture lacks usable joints or joint limits changed. Capture it again.')
        targets[str(motor)] = dict(position_counts=row['position'], speed_counts_s=DEFAULT_ACTION_SPEED)
    return CAPTURE_LABELS[slot], validate_motors(hand, limits, targets)


def build_axis_mappings(hand, settings, settings_path, limits):
    samples = load_samples(settings_path)
    if not samples:
        return {}, {}
    current = context(hand, settings, settings_path)
    mappings, issues = {}, {}
    for slots, joints in ((('flex_open', 'flex_closed'), FLEXION_JOINTS),
                          (('spread_open', 'spread_closed'), SPREAD_JOINTS),
                          (tuple(THUMB_SPREAD_LABELS), ('thumb_abd',))):
        if not any(slot in samples for slot in slots):
            continue
        pair = [samples.get(slot) for slot in slots]
        for joint in joints:
            motor = hand.config.joint_to_motor_map.get(joint)
            if joint not in settings['joint_mapping'] or not limits.ready(motor):
                issues[joint] = 'Visual joint, travel, or direction is not ready'
                continue
            if not all(pair):
                issues[joint] = 'The other visual calibration endpoint is missing'
                continue
            sig = signature(limits, motor)
            try:
                points = []
                for pose in pair:
                    row = pose['joints'][joint]
                    if pose['context'] != current or row['signature'] != sig:
                        raise ValueError('Visual configuration or joint limits changed. Capture again')
                    points.append((pose['visual']['angles'][joint], row['position']))
                if joint in SPREAD_JOINTS:
                    span = abs(points[0][0] - points[1][0])
                    if span < MIN_SPREAD_SPAN_DEG:
                        raise ValueError(f'The spread and close-spread visual angles differ by {span:.1f} degrees; at least {MIN_SPREAD_SPAN_DEG:g}°')
                    mappings[joint] = DemonstrationMapping(sig, points, min_span_deg=MIN_SPREAD_SPAN_DEG)
                else:
                    mappings[joint] = DemonstrationMapping(sig, points)
            except (ValueError, KeyError, TypeError) as exc:
                issues[joint] = str(exc) if isinstance(exc, ValueError) else 'This axis lacks paired angles or positions'
    return mappings, issues
