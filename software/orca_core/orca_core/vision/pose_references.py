"""Follow references can be stored independently of replayable poses."""
import json

from ..motor_poses import pose_path, read_poses

FOLLOW_REFERENCE = {'source': 'follow_reference'}


def reference_path(hand, choice):
    path = pose_path(hand)
    return path.with_name('follow_reference_poses.json') if choice == FOLLOW_REFERENCE else path


def reference_pair(hand, choice):
    if choice == FOLLOW_REFERENCE:
        path = reference_path(hand, choice)
        if not path.is_file():
            raise ValueError('缺少实时跟随专用的张开和闭合参考')
        data = json.loads(path.read_text(encoding='utf-8'))
        poses = [data.get(key) for key in ('open', 'closed')]
        if any(not isinstance(pose, dict) or not isinstance(pose.get('motors'), dict) for pose in poses):
            raise ValueError('实时跟随参考必须包含张开和闭合的舵机位置')
        return poses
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
