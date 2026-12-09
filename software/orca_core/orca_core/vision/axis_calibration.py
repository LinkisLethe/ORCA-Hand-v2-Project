"""Paired visual and encoder endpoints for the four non-thumb fingers."""
import json
from pathlib import Path

from ..commissioning import write_json_atomic
from ..legacy_control import LegacyLimits
from ..motor_poses import capture_positions, validate_motors
from ..motion_speed import DEFAULT_ACTION_SPEED
from .demonstration import DemonstrationMapping, context, signature
from .tracking import FINGER_BASES


FLEXION_JOINTS = tuple(f'{finger}_{axis}' for finger in FINGER_BASES for axis in ('mcp', 'pip'))
SPREAD_JOINTS = tuple(f'{finger}_abd' for finger in FINGER_BASES)
THUMB_JOINTS = ('thumb_cmc', 'thumb_abd', 'thumb_mcp', 'thumb_dip')
CAPTURE_LABELS = {
    'flex_open': '屈伸 · 张手',
    'flex_closed': '屈伸 · 握拳',
    'spread_open': '侧摆 · 展指',
    'spread_closed': '侧摆 · 并指',
}
THUMB_SPREAD_LABELS = {
    'thumb_spread_near': '拇指侧摆 · 靠拢',
    'thumb_spread_far': '拇指侧摆 · 外展',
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
        raise ValueError('视觉分轴标定文件格式无效')
    return data['poses']


def save_sample(settings_path, slot, record):
    poses = load_samples(settings_path)
    poses[slot] = record
    write_json_atomic(sample_path(settings_path), {'version': 1, 'poses': poses})


def _sample_for_hand(hand, settings_path, slot):
    sample = load_samples(settings_path).get(slot)
    if slot not in CAPTURE_LABELS or not sample:
        raise ValueError('请先在「示范标定」保存这组采集。')
    motors = hand.config.joint_to_motor_map
    hardware = sample['context']
    if hardware.get('side') != hand.config.type or hardware.get('motors') != motors:
        raise ValueError('这组采集的机械手配置已更改，请重新采集。')
    return sample


def record_replay_thumb(hand, settings_path, slot, cancelled=lambda: False):
    """Read four thumb positions into a saved sample without changing its calibration pairs."""
    sample = _sample_for_hand(hand, settings_path, slot)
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
    """Validate the original axis group and any separately captured thumb targets."""
    sample = _sample_for_hand(hand, settings_path, slot)
    joints = FLEXION_JOINTS if slot.startswith('flex_') else SPREAD_JOINTS
    thumb = sample.get('replay_thumb', {})
    motors = hand.config.joint_to_motor_map
    targets = {}
    for joint in (*joints, *(name for name in THUMB_JOINTS if name in thumb)):
        motor = motors.get(joint)
        row = thumb[joint] if joint in THUMB_JOINTS else sample['joints'].get(joint)
        if row is None or not limits.ready(motor) or row.get('signature') != signature(limits, motor):
            raise ValueError('这组采集缺少可用关节，或关节限位已更改，请重新采集。')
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
