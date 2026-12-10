"""Independent skeletal flexion mapped between calibrated open/closed motor poses."""
import numpy as np

from ..legacy_control import LegacyLimits
from ..motor_poses import pose_calibration_issue, validate_motors
from .axis_calibration import FLEXION_JOINTS as JOINTS, build_axis_mappings
from .pose_references import reference_pair
from .tracking import FINGER_BASES, bend

DEGREES_PER_COUNT = 360.0 / 4096


def finger_angles(world):
    """Estimate each joint independently; remove lateral spread from MCP flexion."""
    points = np.asarray(world, dtype=float)
    if points.shape != (21, 3) or not np.isfinite(points).all():
        raise ValueError('The full hand is not visible. All 21 three-dimensional hand landmarks are required.')
    lateral = points[17] - points[5]
    width = np.linalg.norm(lateral)
    if width < 1e-8:
        raise ValueError('Palm landmarks overlap. Reposition your hand and try again.')
    lateral /= width
    result = {}
    for finger, base in FINGER_BASES.items():
        metacarpal = points[base] - points[0]
        proximal = points[base + 1] - points[base]
        metacarpal -= np.dot(metacarpal, lateral) * lateral
        proximal -= np.dot(proximal, lateral) * lateral
        mcp = bend(-metacarpal, np.zeros(3), proximal)
        pip = bend(points[base], points[base + 1], points[base + 2])
        result[f'{finger}_mcp'], result[f'{finger}_pip'] = mcp, pip
    return result


def normalized_flexion(angles, tip_open_deg=None):
    tip_open_deg = tip_open_deg or {}
    result = {}
    for joint, angle in angles.items():
        if joint.endswith('_mcp'):
            opening, closing = 8, 85
        else:
            opening, closing = tip_open_deg.get(joint, 8), 90
        result[joint] = float(np.clip((angle - opening) / (closing - opening), 0, 1))
    return result


def finger_flexion(world):
    return normalized_flexion(finger_angles(world))


def load_finger_path(hand, settings, limits, settings_path=None):
    choice = settings.get('finger_pose_follow')
    if choice is None:
        return None
    if not set(JOINTS) <= set(settings['joint_mapping']):
        raise ValueError('Per-finger following requires all eight flexion joints of the four fingers')
    poses = reference_pair(hand, choice)
    paired, arcs, skipped = [{}, {}], {}, {}
    for joint in JOINTS:
        motor = hand.config.joint_to_motor_map.get(joint)
        key = str(motor)
        rows = [pose['motors'].get(key) for pose in poses]
        if any(row is None for row in rows):
            raise ValueError(f'The four-finger reference pose is missing motor positions for {joint} ')
        if not all(isinstance(row, dict) for row in rows):
            raise ValueError(f'Motor {motor}: invalid parameters')
        reason = next((issue for row in rows
                       if (issue := pose_calibration_issue(hand, limits, motor, row))), None)
        if reason:
            skipped[joint] = reason
            continue
        arcs[joint] = limits.arc_for(motor, limits.directions)
        for pair, row in zip(paired, rows):
            target = validate_motors(hand, limits, {key: row}, check_signature=True)[key]
            pair[joint] = LegacyLimits.position_offset(target['position_counts'], arcs[joint])
    if any(abs(paired[1][j] - paired[0][j]) < 20 for j in arcs):
        raise ValueError('Open and closed positions in the four-finger reference poses are too close')
    calibrated = {}
    if settings_path is not None:
        axis_maps, _ = build_axis_mappings(hand, settings, settings_path, limits)
        calibrated = {joint: mapping for joint, mapping in axis_maps.items() if joint in JOINTS}
        for joint, mapping in calibrated.items():
            arcs[joint] = mapping.start, mapping.span
            skipped.pop(joint, None)
    tip_open_deg = settings.get('finger_tip_open_deg', {})
    if not isinstance(tip_open_deg, dict) or any(
            joint not in JOINTS or not joint.endswith('_pip')
            or type(angle) not in (int, float) or not 0 <= angle < 90
            for joint, angle in tip_open_deg.items()):
        raise ValueError('Straight fingertip angles require four-finger tip joint names and values from 0 to 90 degrees.')
    path = FingerPosePath(paired, arcs, skipped, tip_open_deg)
    path.calibrated = calibrated
    return path


class FingerPosePath:
    def __init__(self, paired, arcs, skipped, tip_open_deg=None):
        self.tip_open_deg = tip_open_deg or {}
        self.open, self.closed = paired
        self.arcs, self.skipped = arcs, skipped
        self.calibrated = {}

    def targets(self, flexion):
        return {j: (self.open[j] + flexion[j] * (self.closed[j] - self.open[j]))
                * DEGREES_PER_COUNT for j in self.open}

    def visual_targets(self, angles):
        result = self.targets(normalized_flexion(angles, self.tip_open_deg))
        result.update((joint, mapping.offset(angles[joint]) * DEGREES_PER_COUNT)
                      for joint, mapping in self.calibrated.items())
        return result
