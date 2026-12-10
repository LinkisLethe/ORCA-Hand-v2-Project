"""Follow references can be stored independently of replayable poses."""
import json

from ..commissioning import write_json_atomic
from ..legacy_control import LegacyLimits
from ..motor_poses import calibration_signature, capture_positions, pose_path, read_poses, validate_motors

FOLLOW_REFERENCE = {'source': 'follow_reference'}


def reference_path(hand, choice):
    path = pose_path(hand)
    return path.with_name('follow_reference_poses.json') if choice == FOLLOW_REFERENCE else path


def _load_references(hand):
    path = reference_path(hand, FOLLOW_REFERENCE)
    if not path.is_file():
        raise ValueError('Dedicated open and closed references for live following are missing')
    data = json.loads(path.read_text(encoding='utf-8'))
    if any(not isinstance(data.get(key), dict) or not isinstance(data[key].get('motors'), dict)
           for key in ('open', 'closed')):
        raise ValueError('Live following references must contain open and closed motor positions')
    return data


def reference_pair(hand, choice):
    if choice == FOLLOW_REFERENCE:
        data = _load_references(hand)
        return [data[key] for key in ('open', 'closed')]
    if (not isinstance(choice, dict) or set(choice) != {'pose_ids'}
            or not isinstance(choice['pose_ids'], list) or len(choice['pose_ids']) != 2
            or any(not isinstance(key, str) for key in choice['pose_ids'])
            or len(set(choice['pose_ids'])) != 2):
        raise ValueError('Following references must specify two different open and closed poses')
    saved = read_poses(hand)['poses']
    poses = [saved.get(key) for key in choice['pose_ids']]
    if any(pose is None for pose in poses):
        raise ValueError('An open or closed reference was deleted. Select it again')
    return poses


def read_review_position(hand, settings_path, motor):
    limits = LegacyLimits(hand, settings_path)
    limits.require_ready([motor])
    signature = calibration_signature(hand, limits, motor)
    read = capture_positions(hand, settings_path, (motor,))
    limits = LegacyLimits(hand, settings_path)
    limits.require_ready([motor])
    if signature != calibration_signature(hand, limits, motor):
        raise ValueError('Motor limits changed while reading. Read again.')
    key = str(motor)
    result = validate_motors(hand, limits, read)[key]
    if result['position_counts'] != read[key]['position_counts']:
        raise ValueError('Current position is outside usable travel. Move the joint back within range and read again.')
    return result


def save_reviewed_target(hand, motor, destination, measured):
    kind, name = destination
    key = str(motor)
    if kind == 'reference' and name in ('open', 'closed'):
        path = reference_path(hand, FOLLOW_REFERENCE)
        data = _load_references(hand)
        rows = data[name]['motors']
    elif kind == 'pose':
        path = pose_path(hand)
        data = read_poses(hand)
        pose = data['poses'].get(name)
        if pose is None or key not in pose['motors']:
            raise ValueError('This pose does not contain the selected motor.')
        rows = pose['motors']
    else:
        raise ValueError('Select the following reference or pose to update.')
    speed = rows.get(key, {}).get('speed_counts_s', measured['speed_counts_s'])
    rows[key] = dict(measured, speed_counts_s=speed)
    write_json_atomic(path, data)
