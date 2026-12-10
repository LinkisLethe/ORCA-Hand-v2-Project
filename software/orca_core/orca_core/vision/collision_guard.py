"""Measured encoder/angle mapping and inter-finger command gate."""
import math
from pathlib import Path

import numpy as np

from .collision import FingerCollisionModel, readiness
from ..legacy_control import LegacyLimits
from ..utils.timing import monotonic


class MeasuredMapping:
    """Interpolate measured angles on the saved circular SAFE encoder arc.

    Samples are actual angles at encoder readings, never inferred from limits.
    No extrapolation is allowed; limits and measured coverage both constrain output.
    """
    def __init__(self, motor, start, span, samples):
        self.motor, self.start, self.span = motor, start, span
        self.margin = LegacyLimits.MARGIN
        if not isinstance(samples, list) or len(samples) < 2:
            raise ValueError('Each finger joint needs at least two measured encoder/angle samples')
        pairs = []
        for item in samples:
            count, angle = item['position_counts'], item['angle_deg']
            if type(count) is not int or not 0 <= count < 4096 or isinstance(angle, bool) or not isinstance(angle, (int, float)) or not math.isfinite(angle):
                raise ValueError('Invalid measured joint sample')
            offset = (count - start) % 4096
            if not 0 <= offset <= span:
                raise ValueError('Measured sample outside saved safe arc')
            pairs.append((offset, angle))
        pairs.sort()
        self.counts, self.angles = np.array(pairs, dtype=float).T
        differences = np.diff(self.angles)
        if np.any(np.diff(self.counts) <= 0) or not (np.all(differences > 0) or np.all(differences < 0)):
            raise ValueError('Joint samples must be distinct and strictly monotonic')
        self.high_is_positive = bool(differences[0] > 0)
        low = max(self.margin, self.counts[0])
        high = min(span - self.margin, self.counts[-1])
        if low >= high:
            raise ValueError('Measured coverage does not overlap safe travel')
        self.low_deg, self.high_deg = sorted(np.interp([low, high], self.counts, self.angles))
        self.max_deg_per_count = float(np.max(np.abs(differences / np.diff(self.counts))))

    def angle(self, position):
        LegacyLimits.distance_to_limit(position, 1, (self.start, self.span))
        offset = (position - self.start) % 4096
        if not self.counts[0] <= offset <= self.counts[-1]:
            raise ValueError(f'Motor {self.motor}: position outside measured angle coverage')
        return float(np.interp(offset, self.counts, self.angles))

    def offset(self, angle):
        angle = min(self.high_deg, max(self.low_deg, angle))
        x, y = (self.angles, self.counts) if self.high_is_positive else (self.angles[::-1], self.counts[::-1])
        return float(np.interp(angle, x, y))


class CollisionGuard:
    command_speed = 30

    @classmethod
    def create(cls, settings_path, hand, limits):
        config = readiness(settings_path)
        return None if config is None else cls(config, Path(settings_path).parent, hand, limits)

    def __init__(self, config, root, hand, limits):
        self.model = FingerCollisionModel(root / config['urdf'], root / config['package_root'])
        if config.get('verified_model_sha256') != self.model.digest:
            raise ValueError('Collision model changed or has not been verified against the printed hand')
        self.clearance = self._positive(config, 'clearance_m')
        self.horizon = self._positive(config, 'motion_horizon_s')
        self.lease = self._positive(config, 'feedback_lease_s')
        speed_key = 'measured_speed_bound_counts_s' if config.get('measured_speed_bound_counts_s') is not None else 'speed_bound_counts_s'
        self.speed_bound = self._positive(config, speed_key)
        self.speed_bound_source = 'measured' if speed_key == 'measured_speed_bound_counts_s' else 'assumed'
        if self.lease >= self.horizon:
            raise ValueError('Collision motion horizon must exceed feedback lease plus stopping delay')
        self.maps = {}
        samples = config['joint_samples']
        if set(samples) != self.model.required:
            raise ValueError('Collision protection requires measured angles for all 16 finger joints, including spread joints not used for following.')
        for joint in self.model.required:
            motor = hand.config.joint_to_motor_map[joint]
            limits.require_ready([motor])
            start, span = limits.arc_for(motor, limits.directions)
            saved_signature = config.get('sample_limit_signatures', {}).get(joint)
            signature = dict(motor=motor, endpoints=limits.endpoints[motor], positive_direction=limits.directions[motor])
            if saved_signature is not None and saved_signature != signature:
                raise ValueError(f'{joint}: limits changed since angle sampling; recapture samples')
            self.maps[joint] = MeasuredMapping(motor, start, span, samples[joint])
            if joint in self.model.angle_ranges:
                low, high = self.model.angle_ranges[joint]
                if np.any(self.maps[joint].angles < low - 1e-6) or np.any(self.maps[joint].angles > high + 1e-6):
                    raise ValueError(f'{joint}: measured angles outside URDF range; verify zero and direction')
        self.last_read = -math.inf
        self.message = 'Inter-finger collision guard ready'

    @staticmethod
    def _positive(config, key):
        value = config.get(key)
        if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value) or value <= 0:
            raise ValueError(f'Collision guard requires a positive configured {key}')
        return value

    def read_pose(self, bus):
        self.last_read = monotonic()  # Age of oldest read, not end of batch.
        positions = {j: bus.read_position(m.motor) for j, m in self.maps.items()}
        angles = {j: m.angle(positions[j]) for j, m in self.maps.items()}
        self.check_lease()
        return positions, angles

    def check_lease(self):
        if monotonic() - self.last_read > self.lease:
            raise ValueError('Collision feedback expired; following stopped')

    def decide(self, angles, targets):
        """Gate the next motion window, including independent motor progress.

        All moving joints are bounded in both directions, so different start
        times/speeds cannot bypass this check. Rechecked from feedback each cycle.
        A rejected step halts; it does not automatically escape an overlap.
        """
        self.check_lease()
        moving = {j for j in targets if abs(targets[j] - angles[j]) > 1e-6}
        current = self.model.check(angles, self.clearance)
        if not current.safe:
            self.message = 'Collision hold: ' + ' / '.join(current.pair)
            return 0
        # Keep the same measured upper speed bound for every slower command:
        # do not assume requested speed and actual speed scale linearly.
        bounds = {j: self.maps[j].max_deg_per_count * self.speed_bound * self.horizon if j in moving else 0.0
                  for j in self.model.required}
        result = self.model.check_reachable(angles, bounds, self.clearance)
        self.check_lease()
        if not result.safe:
            self.message = 'Collision hold: ' + ' / '.join(result.pair)
            return 0
        self.message = 'Inter-finger guard / Speed command capped at 30'
        if getattr(self, 'speed_bound_source', None) == 'assumed':
            self.message += ' / Speed bound assumed, not measured'
        return self.command_speed
