"""Legacy velocity following, optionally gated by measured inter-finger geometry."""
from dataclasses import dataclass
import json
import math
from pathlib import Path

from ..commissioning import limit_store_path
from ..legacy_control import LegacyLimits, bus_for
from ..legacy_motion import StepController, TORQUE
from ..manual_limits import direction_path
from ..utils.timing import monotonic
from .follow import FollowBridge, FollowWorker
from .collision import config_path as collision_config_path
from .collision_guard import CollisionGuard


@dataclass(frozen=True)
class EndpointMapping:
    motor: int
    start: int
    span: int
    low_deg: float
    high_deg: float
    high_is_positive: bool
    margin: int = LegacyLimits.MARGIN

    def offset(self, angle):
        fraction = min(1.0, max(0.0, (angle - self.low_deg) / (self.high_deg - self.low_deg)))
        if not self.high_is_positive:
            fraction = 1 - fraction
        return self.margin + fraction * (self.span - 2 * self.margin)

    def angle(self, position):
        fraction = ((position - self.start) % 4096 - self.margin) / (self.span - 2 * self.margin)
        if not self.high_is_positive:
            fraction = 1 - fraction
        return self.low_deg + min(1.0, max(0.0, fraction)) * (self.high_deg - self.low_deg)


def mapping_path(settings_path):
    return Path(settings_path).with_name('vision_legacy_mapping.json')


def build_mappings(hand, settings, settings_path):
    """Use confirmed endpoints only; ambiguous anatomical directions stay offline."""
    path = mapping_path(settings_path)
    overrides = json.loads(path.read_text(encoding='utf-8')) if path.exists() else {}
    if not isinstance(overrides, dict) or set(overrides) - set(settings['joint_mapping']):
        raise ValueError('Vision endpoint mappings contain unknown joints')
    limits = LegacyLimits(hand, settings_path)
    mappings, skipped = {}, {}
    for joint in settings['joint_mapping']:
        mid = hand.config.joint_to_motor_map.get(joint)
        if joint == 'wrist' or mid is None:
            skipped[joint] = 'No visual wrist output' if joint == 'wrist' else 'Motor not configured'
            continue
        if not limits.ready(mid):
            skipped[joint] = 'Mark both endpoints and directions first'
            continue
        entry = overrides.get(joint, {})
        if not isinstance(entry, dict) or set(entry) - {'min_deg', 'max_deg', 'direction_at_max'}:
            raise ValueError(f'{joint}: invalid visual endpoint mapping')
        low, high = hand.config.joint_roms_dict[joint]
        low, high = entry.get('min_deg', low), entry.get('max_deg', high)
        if any(isinstance(v, bool) or not isinstance(v, (float, int)) or not math.isfinite(v) for v in (low, high)) or low >= high:
            raise ValueError(f'{joint}: invalid model angle range')
        # Inward/Outward are the application's flexion labels. Do not infer
        # signed abduction from Left/Right or from the YAML motor inversion.
        names = limits.endpoints[mid]
        default = 'Inward' if joint.endswith(('_mcp', '_pip', '_dip', '_cmc')) and set(names) == {'Inward', 'Outward'} else None
        direction = entry.get('direction_at_max', default)
        if direction is None:
            skipped[joint] = 'Set direction_at_max in vision_legacy_mapping.json'
            continue
        if direction not in names:
            raise ValueError(f'{joint}: direction_at_max must match a saved endpoint label')
        start, span = limits.arc_for(mid, limits.directions)
        mappings[joint] = EndpointMapping(mid, start, span, low, high, direction == limits.directions[mid])
    return limits, mappings, skipped


class VisualCommandBus:
    """Guard visual liveness immediately before legacy nonzero speed writes."""
    def __init__(self, bus, check):
        self.bus, self.check = bus, check

    def __getattr__(self, name):
        return getattr(self.bus, name)

    def sync_speed(self, ids, speed):
        if ids and speed:
            self.check()
        return self.bus.sync_speed(ids, speed)


class LegacyFollowBridge(FollowBridge):
    """One bus owner, one original StepController per independently moving motor."""
    poll_interval_s = 0.005
    deadband_counts = 11

    def __init__(self, settings, settings_path):
        super().__init__(settings)
        self.settings_path = Path(settings_path)
        self.controllers = {}
        self.mappings = {}
        self.skipped = {}
        self.feedback = {}
        self.collision_guard = None
        self._cancelled = lambda: False

    def _check_command(self):
        self.validate_frame(self._frame, monotonic())
        if self._cancelled():
            raise ValueError('Following stopped')
        if self.collision_guard is not None:
            self.collision_guard.check_lease()

    def _record_stamp(self):
        paths = (limit_store_path(self.hand), direction_path(self.hand),
                 self.settings_path.with_name('servo_limits.json'), self.settings_path,
                 mapping_path(self.settings_path), collision_config_path(self.settings_path))
        return tuple(path.read_bytes() if path.exists() else None for path in paths)

    def arm(self, hand, frame, cancelled=lambda: False):
        if self.hand is not None:
            raise ValueError('Stop following before enabling it again')
        self.side = None
        self.validate_frame(frame, monotonic())
        if not hand.is_connected() or hand.motor_client.motor_type != 'sts3215':
            raise ValueError('Connect the STS3215 hand first')
        if frame.side.lower() != hand.config.type:
            raise ValueError('Visual hand side does not match the connected hand')
        limits, mappings, skipped = build_mappings(hand, self.settings, self.settings_path)
        if not mappings:
            raise ValueError('No visual joints are ready. Mark both endpoints and their directions first.')
        self.collision_guard = CollisionGuard.create(self.settings_path, hand, limits)
        if self.collision_guard is not None:
            mappings = {j: self.collision_guard.maps[j] for j in mappings}
        bus = bus_for(hand)
        timeouts = (bus.serial.timeout, getattr(bus.serial, 'write_timeout', None))
        self.hand, self.mappings, self.skipped = hand, mappings, skipped
        self.motor_ids = [m.motor for m in mappings.values()]
        self._cancelled = cancelled
        self._frame = frame
        self.bus = bus
        command_bus = VisualCommandBus(self.bus, self._check_command)
        self.controllers = {joint: StepController(command_bus, limits) for joint in mappings}
        for controller in self.controllers.values():
            controller.directions = dict(limits.directions)
        serial = self.bus.serial
        self._timeouts = timeouts
        try:
            hand.motor_client._stop_load_protection()
            with hand.motor_client._bus_lock:
                serial.timeout, serial.write_timeout = 0.005, 0.2
                angles = {}
                for joint, mapping in mappings.items():
                    position = self.bus.read_position(mapping.motor)
                    limits.distance_to_limit(position, 1, (mapping.start, mapping.span))
                    angles[joint] = mapping.angle(position)
                if self.collision_guard is not None:
                    _, full_pose = self.collision_guard.read_pose(self.bus)
                    result = self.collision_guard.model.check(full_pose, self.collision_guard.clearance)
                    if not result.safe:
                        raise ValueError('Collision at starting pose: ' + ' / '.join(result.pair))
                    # Initialization writes only zero speed. Complete it before
                    # taking the fresh feedback snapshot used for motor motion.
                    for joint, controller in self.controllers.items():
                        controller.prepare([mappings[joint].motor])
            self.validate_frame(frame, monotonic())
            if cancelled():
                raise ValueError('Following startup cancelled')
            self._stamp = self._record_stamp()
            self.targets, self.feedback = angles, {}
            self.last_time, self.last_sequence = monotonic(), None
            self.side, self.active = frame.side, True
        except Exception:
            self.stop()
            raise

    def step(self, frame, now=None):
        if not self.active:
            return
        now = monotonic() if now is None else now
        self.validate_frame(frame, now)
        self._frame = frame
        if not self.hand.is_connected() or self._cancelled():
            raise ValueError('Following stopped or disconnected')
        elapsed = now - self.last_time
        if elapsed >= 1 / self.settings['command_hz']:
            if self._record_stamp() != self._stamp:
                raise ValueError('Endpoint or mapping settings changed; re-enable following')
            if frame.sequence != self.last_sequence:
                dt = min(elapsed, 1 / self.settings['command_hz'])
                alpha = -math.expm1(-dt / self.settings['smoothing_s'])
                max_step = dt * self.settings['max_joint_speed_deg_s']
                for joint, previous in self.targets.items():
                    mapping = self.mappings[joint]
                    angle = min(mapping.high_deg, max(mapping.low_deg, frame.targets[joint]))
                    change = min(max_step, max(-max_step, (angle - previous) * alpha))
                    self.targets[joint] = previous + change
                self.last_time, self.last_sequence = now, frame.sequence
        with self.hand.motor_client._bus_lock:
            collision_positions = None
            collision_speed = None
            if self.collision_guard is not None:
                # No motor keeps driving during the full pose read/check batch.
                for controller in self.controllers.values():
                    controller.halt()
                collision_positions, full_pose = self.collision_guard.read_pose(self.bus)
                collision_speed = self.collision_guard.decide(full_pose, self.targets)
                if not collision_speed:
                    self.targets = {j: full_pose[j] for j in self.targets}
                    for sample in self.feedback.values():
                        sample['moving'] = False
                    return
            for joint, controller in self.controllers.items():
                # Serial reads can block: recheck the frame and cancellation
                # before each motor, rather than sending an entire stale batch.
                self.validate_frame(frame, monotonic())
                if self._cancelled():
                    raise ValueError('Following stopped')
                mapping = self.mappings[joint]
                controller.poll()
                position = (collision_positions[joint] if collision_positions is not None else
                            self.bus.positions[mapping.motor] if mapping.motor in controller.active
                            else self.bus.read_position(mapping.motor))
                offset = (position - mapping.start) % 4096
                controller.limits.distance_to_limit(position, 1, (mapping.start, mapping.span))
                target = mapping.offset(self.targets[joint])
                error = target - offset
                sign = 1 if error > 0 or (error == 0 and target >= mapping.span - mapping.margin) else -1
                blocked = controller.limits.distance_to_limit(position, sign, (mapping.start, mapping.span)) <= controller.limits.MARGIN
                if abs(error) <= self.deadband_counts or blocked:
                    controller.halt()
                else:
                    if controller.active and controller.direction != sign:
                        controller.halt()
                    if not controller.active:
                        self.validate_frame(frame, monotonic())
                        if self._cancelled():
                            raise ValueError('Following stopped')
                        # Preserve endpoint handling; guarded mode caps motor speed.
                        controller.start([mapping.motor], sign, continuous=True, speed=collision_speed)
                self.feedback[joint] = dict(position_counts=position,
                    target_counts=round(mapping.start + target) % 4096,
                    limit_direction=sign if blocked else None,
                    moving=bool(controller.active))

    @property
    def status(self):
        motors = ', '.join(str(mid) for mid in self.motor_ids)
        limited = [str(self.mappings[j].motor) for j, sample in self.feedback.items() if sample['limit_direction']]
        return ('Following / Legacy controller / Motors ' + motors
                + (f' / {len(self.skipped)} joints excluded' if self.skipped else '')
                + (' / ' + self.collision_guard.message if self.collision_guard is not None else '')
                + (' / Limit reached: ' + ', '.join(limited) if limited else ''))

    def stop(self):
        self.active = False
        if self.hand is None:
            return
        errors = []
        with self.hand.motor_client._bus_lock:
            for controller in self.controllers.values():
                try:
                    controller.stop()
                    for mid in controller.modified:
                        self.bus.verify_byte(mid, TORQUE, 0)
                except Exception as exc:
                    errors.append(str(exc))
            if not errors:
                self.bus.serial.timeout, self.bus.serial.write_timeout = self._timeouts
        if errors:
            raise RuntimeError('Legacy stop not confirmed: ' + '; '.join(errors))
        self.hand = None


class LegacyFollowWorker(FollowWorker):
    def __init__(self, tracker, settings, settings_path, *, ui_timeout_s=0.35):
        super().__init__(tracker, settings, ui_timeout_s=ui_timeout_s,
                         bridge=LegacyFollowBridge(settings, settings_path))
