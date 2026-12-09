"""Coupled thumb-root path between two operator-selected saved motor poses."""
from ..motor_poses import pose_calibration_issue, read_poses, validate_motors
from ..legacy_control import LegacyLimits
import statistics

ROOT_JOINTS = ('thumb_cmc', 'thumb_abd')


def load_root_path(hand, settings, limits):
    choice = settings.get('thumb_root_hold')
    if choice is None:
        return None
    if (not isinstance(choice, dict) or set(choice) != {'pose_ids'} or
            not isinstance(choice['pose_ids'], list) or len(choice['pose_ids']) != 2 or
            any(not isinstance(p, str) for p in choice['pose_ids']) or len(set(choice['pose_ids'])) != 2):
        raise ValueError('thumb_root_hold requires two distinct saved pose_ids: open, closed')
    data = read_poses(hand)['poses']
    poses = [data.get(key) for key in choice['pose_ids']]
    if any(p is None for p in poses):
        raise ValueError('拇指根部约束姿态已删除，请重新选择')
    joints = list(ROOT_JOINTS) + [j for j in hand.config.joint_to_motor_map
                                 if not j.startswith('thumb_') and j.endswith(('_mcp', '_pip'))]
    paired = []
    arcs = {}
    for pose in poses:
        selected = {}
        for joint in joints:
            motor = hand.config.joint_to_motor_map.get(joint)
            row = pose['motors'].get(str(motor))
            if row is None:
                if joint in ROOT_JOINTS:
                    raise ValueError(f'约束姿态缺少 {joint} 的电机位置')
                continue
            if joint not in ROOT_JOINTS and isinstance(row, dict) and pose_calibration_issue(hand, limits, motor, row):
                continue
            selected[str(motor)] = row
            arcs[joint] = limits.arc_for(motor, limits.directions)
        rows = validate_motors(hand, limits, selected, check_signature=True)
        paired.append({j: LegacyLimits.position_offset(rows[str(hand.config.joint_to_motor_map[j])]['position_counts'], arcs[j])
                       for j in joints if str(hand.config.joint_to_motor_map[j]) in rows})
    return ThumbRootPath(paired, arcs)


class ThumbRootPath:
    def __init__(self, paired, arcs):
        self.open, self.closed = paired
        self.arcs = arcs
        self.references = [j for j in self.open.keys() & self.closed.keys()
                           if j not in ROOT_JOINTS and abs(self.closed[j] - self.open[j]) >= 20]
        if not self.references:
            raise ValueError('两组姿态缺少可区分张开/握拳的四指位置')
        self.extent_deg = max(abs(self.closed[j] - self.open[j]) * 360 / 4096 for j in ROOT_JOINTS)

    def targets(self, progress):
        progress = min(1., max(0., progress))
        return {j: round(self.arcs[j][0] + self.open[j] + progress * (self.closed[j] - self.open[j])) % 4096
                for j in ROOT_JOINTS}

    def progress_for(self, mappings, angles):
        values = [(mappings[j].offset(angles[j]) - self.open[j]) / (self.closed[j] - self.open[j])
                  for j in self.references if j in mappings and j in angles]
        if not values:
            raise ValueError('当前视觉映射没有四指屈伸目标，不能推算拇指避让路径')
        return min(1., max(0., statistics.median(values)))

    def require_references(self, mappings):
        if not any(j in mappings for j in self.references):
            raise ValueError('当前视觉映射没有四指屈伸目标，不能推算拇指避让路径')

    def project(self, positions):
        delta = {j: self.closed[j] - self.open[j] for j in ROOT_JOINTS}
        denominator = sum(d * d for d in delta.values())
        if denominator == 0:
            return 0.
        value = sum((LegacyLimits.position_offset(positions[j], self.arcs[j]) - self.open[j]) * delta[j]
                    for j in ROOT_JOINTS) / denominator
        return min(1., max(0., value))

    def contains(self, positions, tolerance):
        # Each controller stops within its own encoder deadband. A least-squares
        # projection can exceed that deadband on one axis even when BOTH motors
        # reached the same paired target, leaving all other fingers held forever.
        # Intersect the shared progress intervals allowed by those two deadbands.
        low, high = 0., 1.
        offsets = {j: LegacyLimits.position_offset(positions[j], self.arcs[j]) for j in ROOT_JOINTS}
        for joint in ROOT_JOINTS:
            delta = self.closed[joint] - self.open[joint]
            if delta == 0:
                if abs(offsets[joint] - self.open[joint]) > tolerance:
                    return False
                continue
            # targets() rounds to integer encoder counts. Include its half-count
            # quantization when finding candidates, then check the rounded pair.
            a, b = sorted((offsets[joint] - self.open[joint] + sign * (tolerance + .5)) / delta
                          for sign in (-1, 1))
            low, high = max(low, a), min(high, b)
            if low > high:
                return False
        nearest = self.targets((low + high) / 2)
        return all(abs(offsets[j] - LegacyLimits.position_offset(nearest[j], self.arcs[j])) <= tolerance
                   for j in ROOT_JOINTS)
