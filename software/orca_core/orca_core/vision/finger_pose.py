"""Independent skeletal flexion mapped between calibrated open/closed motor poses."""
import numpy as np

from ..legacy_control import LegacyLimits
from ..motor_poses import read_poses, validate_motors
from .tracking import FINGER_BASES, bend

JOINTS = tuple(f'{finger}_{joint}' for finger in FINGER_BASES for joint in ('mcp', 'pip'))
DEGREES_PER_COUNT = 360.0 / 4096


def finger_flexion(world):
    """Estimate each joint independently; remove lateral spread from MCP flexion."""
    points = np.asarray(world, dtype=float)
    if points.shape != (21, 3) or not np.isfinite(points).all():
        raise ValueError('需要完整的21个三维骨架点')
    lateral = points[17] - points[5]
    width = np.linalg.norm(lateral)
    if width < 1e-8:
        raise ValueError('手掌骨架点重合')
    lateral /= width
    result = {}
    for finger, base in FINGER_BASES.items():
        metacarpal = points[base] - points[0]
        proximal = points[base + 1] - points[base]
        metacarpal -= np.dot(metacarpal, lateral) * lateral
        proximal -= np.dot(proximal, lateral) * lateral
        mcp = bend(-metacarpal, np.zeros(3), proximal)
        pip = bend(points[base], points[base + 1], points[base + 2])
        # Small extension noise is neutral; reach the recorded fist without
        # requiring the visual model to hit an exact theoretical 90 degrees.
        result[f'{finger}_mcp'] = float(np.clip((mcp - 8) / 77, 0, 1))
        result[f'{finger}_pip'] = float(np.clip((pip - 8) / 82, 0, 1))
    return result


def load_finger_path(hand, settings, limits):
    choice = settings.get('finger_pose_follow')
    if choice is None:
        return None
    if (not isinstance(choice, dict) or set(choice) != {'pose_ids'}
            or not isinstance(choice['pose_ids'], list) or len(choice['pose_ids']) != 2
            or any(not isinstance(key, str) for key in choice['pose_ids'])
            or len(set(choice['pose_ids'])) != 2):
        raise ValueError('finger_pose_follow requires two distinct saved pose_ids: open, closed')
    if not set(JOINTS) <= set(settings['joint_mapping']):
        raise ValueError('逐指跟随需要四指的8个屈伸关节')
    poses = read_poses(hand)['poses']
    paired, arcs = [], {}
    for key in choice['pose_ids']:
        if key not in poses:
            raise ValueError('四指张开/握拳参考姿态已删除，请重新选择')
        selected = {}
        for joint in JOINTS:
            motor = hand.config.joint_to_motor_map.get(joint)
            row = poses[key]['motors'].get(str(motor))
            if row is None:
                raise ValueError(f'四指参考姿态缺少 {joint} 的电机位置')
            selected[str(motor)] = row
            arcs[joint] = limits.arc_for(motor, limits.directions)
        rows = validate_motors(hand, limits, selected, check_signature=True)
        paired.append({j: LegacyLimits.position_offset(
            rows[str(hand.config.joint_to_motor_map[j])]['position_counts'], arcs[j]) for j in JOINTS})
    if any(abs(paired[1][j] - paired[0][j]) < 20 for j in JOINTS):
        raise ValueError('四指参考姿态的张开/握拳位置过于接近')
    return FingerPosePath(paired, arcs)


class FingerPosePath:
    def __init__(self, paired, arcs):
        self.open, self.closed = paired
        self.arcs = arcs

    def targets(self, flexion):
        return {j: (self.open[j] + flexion[j] * (self.closed[j] - self.open[j]))
                * DEGREES_PER_COUNT for j in JOINTS}
