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
        raise ValueError('缺少实时跟随专用的张开和闭合参考')
    data = json.loads(path.read_text(encoding='utf-8'))
    if any(not isinstance(data.get(key), dict) or not isinstance(data[key].get('motors'), dict)
           for key in ('open', 'closed')):
        raise ValueError('实时跟随参考必须包含张开和闭合的舵机位置')
    return data


def reference_pair(hand, choice):
    if choice == FOLLOW_REFERENCE:
        data = _load_references(hand)
        return [data[key] for key in ('open', 'closed')]
    if (not isinstance(choice, dict) or set(choice) != {'pose_ids'}
            or not isinstance(choice['pose_ids'], list) or len(choice['pose_ids']) != 2
            or any(not isinstance(key, str) for key in choice['pose_ids'])
            or len(set(choice['pose_ids'])) != 2):
        raise ValueError('跟随参考必须指定张开和闭合两个不同的姿态')
    saved = read_poses(hand)['poses']
    poses = [saved.get(key) for key in choice['pose_ids']]
    if any(pose is None for pose in poses):
        raise ValueError('张开或闭合参考已删除，请重新选择')
    return poses


def read_review_position(hand, settings_path, motor):
    limits = LegacyLimits(hand, settings_path)
    limits.require_ready([motor])
    signature = calibration_signature(hand, limits, motor)
    read = capture_positions(hand, settings_path, (motor,))
    limits = LegacyLimits(hand, settings_path)
    limits.require_ready([motor])
    if signature != calibration_signature(hand, limits, motor):
        raise ValueError('读取期间舵机限位变化，请重新读取。')
    key = str(motor)
    result = validate_motors(hand, limits, read)[key]
    if result['position_counts'] != read[key]['position_counts']:
        raise ValueError('当前位置超出可用行程，请把关节移回范围内再读取。')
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
            raise ValueError('这个动作里没有所选舵机。')
        rows = pose['motors']
    else:
        raise ValueError('请选择要更新的跟随参考或动作。')
    speed = rows.get(key, {}).get('speed_counts_s', measured['speed_counts_s'])
    rows[key] = dict(measured, speed_counts_s=speed)
    write_json_atomic(path, data)
