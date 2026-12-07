"""Named motor targets stored separately from operator endpoint calibration."""
import copy
import json
from pathlib import Path
import uuid

from .commissioning import write_json_atomic
from .legacy_control import LegacyLimits, bus_for

MIDPOINT = 'midpoint'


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
    return dict(joint=joint, endpoints=limits.endpoints[mid], positive_direction=limits.directions[mid])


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
        if type(speed) is not int or not 30 <= speed <= 300:
            raise ValueError(f'Motor {mid}: speed must be an integer in 30..300 counts/s')
        start, span = limits.arc_for(mid, limits.directions)
        offset = (position - start) % 4096
        tolerance = limits.ENDPOINT_TOLERANCE
        if not limits.MARGIN - tolerance <= offset <= span - limits.MARGIN + tolerance:
            raise ValueError(f'Motor {mid}: target must remain inside its marked travel with 35-count clearance')
        signature = calibration_signature(hand, limits, mid)
        if check_signature and entry.get('calibration') != signature:
            raise ValueError(f'Motor {mid}: calibration changed; review and save this pose again')
        # Small feedback overruns use the existing boundary in both saved poses
        # and commands; the recorded endpoints and motion margin never expand.
        position = (start + max(limits.MARGIN, min(span - limits.MARGIN, offset))) % 4096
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


def capture_positions(hand, settings_path):
    """Read positions only; never change operating mode, speed, or torque."""
    rows = midpoint_motors(hand, settings_path)
    with hand.motor_client._bus_lock:
        bus = bus_for(hand)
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
    if any(entry['name'] == name and key != pose_id for key, entry in data['poses'].items()):
        raise ValueError('That pose name already exists')
    if pose_id == MIDPOINT:
        raise ValueError('Create a named pose to customize the built-in midpoint')
    if pose_id is not None and pose_id not in data['poses']:
        raise ValueError('Pose was removed; create it again')
    previous = data['poses'].get(pose_id)
    def targets(values):
        return {key: (item.get('position_counts'), item.get('speed_counts_s'))
                for key, item in values.items()}
    if previous is not None and previous['name'] != name and targets(motors) == targets(previous['motors']):
        # Renaming must not alter targets or silently re-confirm calibration.
        entries = previous['motors']
    else:
        entries = validate_motors(hand, LegacyLimits(hand, settings_path), motors)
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
    if pose_id not in data['poses']:
        raise ValueError('Selected pose no longer exists')
    pose = data['poses'][pose_id]
    return pose['name'], validate_motors(hand, limits, pose['motors'], check_signature=True)
