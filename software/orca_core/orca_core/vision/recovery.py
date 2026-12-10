"""Readable follow faults."""
import re

from ..joint_jog import JOINT_LABELS


def explain_fault(message, motor_map):
    match = re.search(r'ID (\d+): Unexpected movement direction \(command ([+-]\d+), encoder (\d+) -> (\d+), delta ([+-]\d+) counts\)', message)
    if match:
        motor, sign, start, end, delta = match.groups()
        detail = message[match.end():].removeprefix('; stopped').strip()
        joint = next((j for j, mid in motor_map.items() if mid == int(motor)), '')
        return (f'Fault: {motor} motor ({JOINT_LABELS.get(joint, joint)}) moved opposite to the commanded direction. '
                f'The command requested encoder {"increase" if int(sign) > 0 else "decrease"}; actual {start} -> {end} ({delta} counts). '
                'Following paused. Check whether the joint is obstructed or pulled by another joint; you can also try returning to the default pose.'
                + detail)
    return 'Fault: ' + message
