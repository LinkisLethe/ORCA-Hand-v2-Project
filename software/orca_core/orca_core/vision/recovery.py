"""Readable follow faults and an explicit saved natural-open recovery target."""
import re

from ..joint_jog import JOINT_LABELS
from ..legacy_control import LegacyLimits
from ..motor_poses import validate_motors
from .demonstration import load_store, signature
from .pose_references import reference_pair
from .thumb_root import ROOT_JOINTS, load_root_path


def explain_fault(message, motor_map):
    match = re.search(r'ID (\d+): Unexpected movement direction \(command ([+-]\d+), encoder (\d+) -> (\d+), delta ([+-]\d+) counts\)', message)
    if match:
        motor, sign, start, end, delta = match.groups()
        detail = message[match.end():].removeprefix('; stopped').strip()
        joint = next((j for j, mid in motor_map.items() if mid == int(motor)), '')
        return (f'故障原因：{motor} 号舵机（{JOINT_LABELS.get(joint, joint)}）运动方向与指令相反。'
                f'指令要求编码器{"增加" if int(sign) > 0 else "减少"}，实际 {start} → {end}（{delta} 计数）。'
                '已暂停跟随。请检查关节是否受阻或被牵动；也可尝试返回自然张开。'
                + detail)
    return '故障原因：' + message


def natural_open_target(hand, settings, settings_path):
    matches = [p for p in load_store(settings_path)['poses']
               if p.get('name', '').strip().casefold() in ('naturally open', 'nature open', 'natural open', '自然张开')]
    if len(matches) != 1:
        raise ValueError('需要唯一一组 Naturally open（自然张开）示范，请先保存或整理同名示范')
    limits = LegacyLimits(hand, settings_path)
    rows = {}
    choice = settings.get('natural_open_reference')
    thumb = reference_pair(hand, choice)[0]['motors'] if choice is not None else {}
    natural_thumb = {}
    for joint, motor in hand.config.joint_to_motor_map.items():
        if joint == 'wrist':
            continue
        if choice is not None and joint in ROOT_JOINTS:
            if str(motor) not in thumb:
                raise ValueError(f'{motor} 号缺少自然张开位置。')
            natural_thumb[str(motor)] = thumb[str(motor)]
            continue
        row = matches[0]['joints'].get(joint)
        if row is None or row['signature'] != signature(limits, motor):
            raise ValueError(f'{JOINT_LABELS.get(joint, joint)}：自然张开示范缺少位置或限位方向已改变')
        rows[str(motor)] = dict(position_counts=row['position'], speed_counts_s=180)
    if natural_thumb:
        rows.update(validate_motors(hand, limits, natural_thumb, check_signature=True))
    path = load_root_path(hand, settings, limits) if choice is None else None
    if path is not None:
        for joint, position in path.targets(0).items():
            rows[str(hand.config.joint_to_motor_map[joint])]['position_counts'] = position
    return 'Naturally open', validate_motors(hand, limits, rows)
