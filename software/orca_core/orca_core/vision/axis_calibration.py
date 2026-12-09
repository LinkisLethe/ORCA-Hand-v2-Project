"""Paired visual and encoder endpoints for the four non-thumb fingers."""
import json
from pathlib import Path

from ..commissioning import write_json_atomic
from .demonstration import DemonstrationMapping, context, signature
from .tracking import FINGER_BASES


FLEXION_JOINTS = tuple(f'{finger}_{axis}' for finger in FINGER_BASES for axis in ('mcp', 'pip'))
SPREAD_JOINTS = tuple(f'{finger}_abd' for finger in FINGER_BASES)
CAPTURE_LABELS = {
    'flex_open': '屈伸 · 张手',
    'flex_closed': '屈伸 · 握拳',
    'spread_open': '侧摆 · 展指',
    'spread_closed': '侧摆 · 并指',
}


def sample_path(settings_path):
    return Path(settings_path).with_name('vision_axis_calibration.json')


def load_samples(settings_path):
    path = sample_path(settings_path)
    if not path.is_file():
        return {}
    data = json.loads(path.read_text(encoding='utf-8'))
    if not isinstance(data, dict) or data.get('version') != 1 or not isinstance(data.get('poses'), dict):
        raise ValueError('视觉分轴标定文件格式无效')
    return data['poses']


def save_sample(settings_path, slot, record):
    poses = load_samples(settings_path)
    poses[slot] = record
    write_json_atomic(sample_path(settings_path), {'version': 1, 'poses': poses})


def build_axis_mappings(hand, settings, settings_path, limits):
    samples = load_samples(settings_path)
    if not samples:
        return {}, {}
    current = context(hand, settings, settings_path)
    mappings, issues = {}, {}
    for slots, joints in ((('flex_open', 'flex_closed'), FLEXION_JOINTS),
                          (('spread_open', 'spread_closed'), SPREAD_JOINTS)):
        if not any(slot in samples for slot in slots):
            continue
        pair = [samples.get(slot) for slot in slots]
        for joint in joints:
            motor = hand.config.joint_to_motor_map.get(joint)
            if joint not in settings['joint_mapping'] or not limits.ready(motor):
                issues[joint] = '视觉关节、行程或方向未就绪'
                continue
            if not all(pair):
                issues[joint] = '还缺另一端视觉标定'
                continue
            sig = signature(limits, motor)
            try:
                points = []
                for pose in pair:
                    row = pose['joints'][joint]
                    if pose['context'] != current or row['signature'] != sig:
                        raise ValueError('视觉配置或关节限位有变化，需要重新采集')
                    points.append((pose['visual']['angles'][joint], row['position']))
                mappings[joint] = DemonstrationMapping(sig, points)
            except (ValueError, KeyError, TypeError) as exc:
                issues[joint] = str(exc) if isinstance(exc, ValueError) else '这一轴缺少成对的角度或位置'
    return mappings, issues
