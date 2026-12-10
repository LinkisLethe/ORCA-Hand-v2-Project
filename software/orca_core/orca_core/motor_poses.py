"""Named motor targets stored separately from operator endpoint calibration."""
import copy
import json
from pathlib import Path
import uuid

from .commissioning import write_json_atomic
from .legacy_control import LegacyLimits, bus_for
from .motion_speed import valid_motor_speed

MIDPOINT = 'midpoint'
POSE_LABELS = {
    'paper': 'Open hand', 'rock': 'Closed fist', 'scissors': 'Scissors', 'pinch': 'Pinch',
    'power_grasp': 'Full-hand grasp', 'fan_out': 'Spread fingers', 'fan_in': 'Close spread', 'spread_grasp': 'Spread then grasp',
}
POSE_ALIASES = {label.casefold(): key for key, label in POSE_LABELS.items()}


def canonical_pose_name(name):
    name = name.strip().casefold() if isinstance(name, str) else ''
    return POSE_ALIASES.get(name, name)


def pose_display_name(name):
    return POSE_LABELS.get(canonical_pose_name(name), name)


def sequence_pose_matches(poses, name):
    key = canonical_pose_name(name)
    exact = [pose for pose in poses if pose['name'].casefold() == name.casefold()]
    if exact and key != 'rock':
        return exact
    return [pose for pose in poses if canonical_pose_name(pose['name']) == key]


class PoseValidationError(ValueError):
    """A pose was rejected before any motion commands were sent."""


def pose_path(hand):
    return Path(hand.config.calibration_path).with_name('motor_poses.json')


def read_poses(hand):
    path = pose_path(hand)
    if not path.exists():
        return {'schema_version': 1, 'startup': None, 'poses': {}}
    data = json.loads(path.read_text(encoding='utf-8'))
    if not isinstance(data, dict) or data.get('schema_version') != 1 or not isinstance(data.get('poses'), dict):
        raise ValueError('Invalid motor_poses.json')
    # The former built-in choice is removed, including its implicit auto-motion.
    startup = data.get('startup')
    if startup == MIDPOINT or not isinstance(startup, str) or startup not in data['poses']:
        # A missing default must not prevent reading/updating existing poses.
        # Never silently choose a different pose for automatic movement.
        data['startup'] = None
    return data


def calibration_signature(hand, limits, mid):
    joint = next(j for j, motor in hand.config.joint_to_motor_map.items() if motor == mid)
    signature = dict(joint=joint, endpoints=limits.endpoints[mid], positive_direction=limits.directions[mid])
    if mid in limits.pose_revisions:
        signature['revision'] = limits.pose_revisions[mid]
    return signature


def pose_calibration_issue(hand, limits, mid, entry):
    if not limits.ready(mid):
        return 'limits/direction unconfirmed'
    if entry.get('calibration') != calibration_signature(hand, limits, mid):
        return 'pose target needs confirmation'
    return None


def validate_motors(hand, limits, motors, *, check_signature=False):
    if not isinstance(motors, dict) or not motors:
        raise ValueError('Include at least one motor')
    result = copy.deepcopy(motors)
    for key, entry in result.items():
        if not isinstance(key, str) or not key.isdigit() or str(int(key)) != key or int(key) not in hand.config.motor_ids:
            raise ValueError(f'Unknown motor: {key}')
        mid = int(key)
        if not isinstance(entry, dict):
            raise ValueError(f'Motor {mid}: invalid parameters')
        limits.require_ready([mid])
        position, speed = entry.get('position_counts'), entry.get('speed_counts_s')
        if type(position) is not int or not 0 <= position <= 4095:
            raise ValueError(f'Motor {mid}: target must be an integer in 0..4095 counts')
        if not valid_motor_speed(speed):
            raise ValueError(f'Motor {mid}: speed must be an integer in 30..32767 counts/s')
        start, span = limits.arc_for(mid, limits.directions)
        signature = calibration_signature(hand, limits, mid)
        if check_signature and entry.get('calibration') != signature:
            raise ValueError(f'Motor {mid}: calibration changed; review and save this pose again')
        position = LegacyLimits.clamp_position(position, (start, span))
        result[key] = dict(position_counts=position, speed_counts_s=speed, calibration=signature)
    return result


def midpoint_motors(hand, settings_path):
    limits = LegacyLimits(hand, settings_path)
    rows = {}
    for mid in hand.config.motor_ids:
        if limits.ready(mid):
            start, span = limits.arc_for(mid, limits.directions)
            rows[str(mid)] = dict(position_counts=round(start + span / 2) % 4096, speed_counts_s=180)
    return rows


def capture_positions(hand, settings_path, motor_ids=None):
    """Read positions only; never change operating mode, speed, or torque."""
    rows = midpoint_motors(hand, settings_path)
    if motor_ids is not None:
        rows = {key: row for key, row in rows.items() if int(key) in motor_ids}
    with hand.motor_client._bus_lock:
        bus = bus_for(hand, 'capture_pose')
        for mid, entry in rows.items():
            entry['position_counts'] = bus.read_position(int(mid))
    return rows


def save_pose(hand, settings_path, pose_id, name, motors):
    name = name.strip()
    if not name or len(name) > 80:
        raise ValueError('Enter a pose name (1..80 characters)')
    if name == 'Automatic midpoint (built-in)':
        raise ValueError('Choose a name different from the built-in midpoint')
    data = read_poses(hand)
    if canonical_pose_name(name) == 'rock':
        name = 'rock'
        if any(canonical_pose_name(entry['name']) == 'rock' and key != pose_id
               for key, entry in data['poses'].items()):
            raise ValueError('Closed fist already exists. Edit the existing pose.')
    elif any(entry['name'] == name and key != pose_id for key, entry in data['poses'].items()):
        raise ValueError('That pose name already exists')
    if pose_id == MIDPOINT:
        raise ValueError('Create a named pose to customize the built-in midpoint')
    if pose_id is not None and pose_id not in data['poses']:
        raise ValueError('Pose was removed; create it again')
    limits = LegacyLimits(hand, settings_path)
    previous = data['poses'].get(pose_id, {}).get('motors', {})
    preserved = {}
    if previous and isinstance(motors, dict):
        for mid in hand.config.motor_ids:
            key = str(mid)
            if key not in previous or key not in motors or not isinstance(motors[key], dict):
                continue
            if not limits.ready(mid):
                preserved[key] = previous[key]
                continue
            current = calibration_signature(hand, limits, mid)
            # A bulk save must not make this motor's old target playable.
            if previous[key].get('calibration') != current and motors[key].get('calibration') != current:
                preserved[key] = previous[key]
    if preserved:
        edits = {key: row for key, row in motors.items() if key not in preserved}
        entries = validate_motors(hand, limits, edits) if edits else {}
        entries = {key: preserved[key] if key in preserved else entries[key] for key in motors}
    else:
        entries = validate_motors(hand, limits, motors)
    pose_id = pose_id or uuid.uuid4().hex
    data['poses'][pose_id] = dict(name=name, motors=entries)
    write_json_atomic(pose_path(hand), data)
    return pose_id


def set_startup_pose(hand, settings_path, pose_id):
    data = read_poses(hand)
    if pose_id is not None:
        if pose_id not in data['poses']:
            raise ValueError('Save the pose before using it on connection')
        validate_motors(hand, LegacyLimits(hand, settings_path), data['poses'][pose_id]['motors'], check_signature=True)
    data['startup'] = pose_id
    write_json_atomic(pose_path(hand), data)


def delete_pose(hand, pose_id):
    data = read_poses(hand)
    if pose_id not in data['poses']:
        raise ValueError('Select a saved pose to delete')
    del data['poses'][pose_id]
    if data['startup'] == pose_id:
        data['startup'] = None
    write_json_atomic(pose_path(hand), data)


def resolve_pose(hand, limits, pose_id=None):
    data = read_poses(hand)
    pose_id = data['startup'] if pose_id is None else pose_id
    if pose_id is None:
        return 'No startup pose selected', {}
    if pose_id == MIDPOINT:
        return 'midpoint', None
    pose = _saved_pose(data, pose_id)
    return pose['name'], validate_motors(hand, limits, pose['motors'], check_signature=True)


def _saved_pose(data, pose_id):
    if pose_id not in data['poses']:
        raise ValueError('Selected pose no longer exists')
    return data['poses'][pose_id]


def resolve_calibrated_pose(hand, limits, pose_id):
    pose = _saved_pose(read_poses(hand), pose_id)
    motors = pose['motors']
    skipped = []
    if isinstance(motors, dict):
        motors = motors.copy()
        for mid in hand.config.motor_ids:
            key = str(mid)
            if key not in motors or not isinstance(motors[key], dict):
                continue
            reason = pose_calibration_issue(hand, limits, mid, motors[key])
            if reason is None:
                continue
            skipped.append(f'{mid}: {reason}')
            del motors[key]
    if motors or not skipped:
        motors = validate_motors(hand, limits, motors, check_signature=True)
    return pose['name'], motors, skipped
