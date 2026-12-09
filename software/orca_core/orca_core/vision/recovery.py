"""Readable follow faults."""
import re

from ..joint_jog import JOINT_LABELS


def explain_fault(message, motor_map):
    match = re.search(r'ID (\d+): Unexpected movement direction \(command ([+-]\d+), encoder (\d+) -> (\d+), delta ([+-]\d+) counts\)', message)
    if match:
        motor, sign, start, end, delta = match.groups()
        detail = message[match.end():].removeprefix('; stopped').strip()
        joint = next((j for j, mid in motor_map.items() if mid == int(motor)), '')
        return (f'故障原因：{motor} 号舵机（{JOINT_LABELS.get(joint, joint)}）运动方向与指令相反。'
                f'指令要求编码器{"增加" if int(sign) > 0 else "减少"}，实际 {start} → {end}（{delta} 计数）。'
                '已暂停跟随。请检查关节是否受阻或被牵动；也可尝试返回默认姿态。'
                + detail)
    return '故障原因：' + message
