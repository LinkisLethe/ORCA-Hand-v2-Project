"""Legacy velocity following, optionally gated by measured inter-finger geometry."""
from dataclasses import dataclass
import json
import math
from pathlib import Path

from ..commissioning import limit_store_path
from ..motion_speed import DEFAULT_ACTION_SPEED, load_action_speed, target_brake_distance
from ..legacy_control import LegacyLimits, bus_for
from ..legacy_motion import ACCELERATION, LOCK, MODE, TORQUE, StepController
from ..manual_limits import direction_path
from ..utils.timing import monotonic
from .axis_calibration import FLEXION_JOINTS, SPREAD_JOINTS, build_axis_mappings, sample_path as axis_sample_path
from .follow import FollowBridge, FollowWorker, TrackingUnavailable
from .collision import config_path as collision_config_path
from .collision_guard import CollisionGuard
from .demonstration import DemonstrationMapping, build_demo_mappings, load_store, signature, store_path as demonstration_path
from .thumb_root import load_root_path, ROOT_JOINTS
from .reversal import ReversalGate
from .finger_pose import finger_angles, load_finger_path
from .pose_references import reference_pair, reference_path
from .tracking import thumb_tip_angle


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
        fraction = (LegacyLimits.position_offset(position, (self.start, self.span)) - self.margin) / (self.span - 2 * self.margin)
        if not self.high_is_positive:
            fraction = 1 - fraction
        return self.low_deg + min(1.0, max(0.0, fraction)) * (self.high_deg - self.low_deg)


def smooth_speed_step(error, alpha, budget):
    """Smooth within 70..100% of the speed budget, without overshooting."""
    distance = abs(error)
    step = min(distance, budget, max(distance * alpha, budget * 0.7))
    return math.copysign(step, error)


def angle_at_offset(mapping, offset):
    """Retain fractional target counts without passing floats as encoder reads."""
    lower = math.floor(offset)
    fraction = offset - lower
    a = mapping.angle((mapping.start + lower) % 4096)
    b = mapping.angle((mapping.start + lower + 1) % 4096)
    return a + fraction * (b - a)


def mapping_path(settings_path):
    return Path(settings_path).with_name('vision_legacy_mapping.json')


def thumb_tip_mapping(hand, limits, reference, open_deg=0.0):
    joint = 'thumb_dip'
    motor = hand.config.joint_to_motor_map[joint]
    current = signature(limits, motor)
    if not isinstance(reference, dict) or reference.get('calibration') != current:
        raise ValueError('Thumb tip limits changed. Confirm the straight position again')
    straight = reference.get('position_counts')
    start, span = current['start'], current['span']
    if type(straight) is not int or not 0 <= straight < 4096 or limits.clamp_position(straight, (start, span)) != straight:
        raise ValueError('Thumb tip straight position is outside safe travel')
    inward_is_positive = current['positive'] == 'Inward'
    inward = (start + (span - limits.MARGIN if inward_is_positive else limits.MARGIN)) % 4096
    _, high = hand.config.joint_roms_dict[joint]
    if (type(open_deg) not in (int, float) or not math.isfinite(open_deg)
            or not 0 <= open_deg <= min(30, high - 5)):
        raise ValueError('Thumb tip straight-angle tolerance must be within 0 to 30 degrees and at least 5 degrees below the flexed endpoint')
    mapping = DemonstrationMapping(current, [(float(open_deg), straight), (high, inward)])
    if mapping.high_is_positive != inward_is_positive:
        raise ValueError('Thumb tip straight position conflicts with the flexion direction')
    return mapping


def build_mappings(hand, settings, settings_path):
    limits, mappings, skipped = _build_unconstrained_mappings(hand, settings, settings_path)
    axis_maps, axis_issues = build_axis_mappings(hand, settings, settings_path, limits)
    for joint in (*SPREAD_JOINTS, 'thumb_abd'):
        if joint in axis_maps:
            mappings[joint] = axis_maps[joint]
            skipped.pop(joint, None)
        elif joint in axis_issues and joint not in mappings:
            skipped[joint] = axis_issues[joint]
    finger_path = load_finger_path(hand, settings, limits, settings_path)
    root_path = load_root_path(hand, settings, limits)
    servo_joints = list(ROOT_JOINTS) if root_path is not None else []
    if finger_path is not None:
        servo_joints.extend(finger_path.arcs)
        for joint, reason in finger_path.skipped.items():
            mappings.pop(joint, None)
            skipped[joint] = reason
    for joint in servo_joints:
        motor = hand.config.joint_to_motor_map[joint]
        start, span = limits.arc_for(motor, limits.directions)
        # Servo-degree coordinates cover the whole marked arc, even if the
        # chosen fixed target lies beyond the visual demonstration examples.
        mappings[joint] = EndpointMapping(motor, start, span, limits.MARGIN * 360 / 4096,
                                         (span - limits.MARGIN) * 360 / 4096, True)
        skipped.pop(joint, None)
    if root_path is not None:
        root_path.require_references(mappings)
    reference = settings.get('thumb_tip_straight')
    if reference is not None and 'thumb_dip' in mappings:
        try:
            mappings['thumb_dip'] = thumb_tip_mapping(hand, limits, reference, settings.get('thumb_tip_open_deg', 0.0))
        except ValueError as exc:
            mappings.pop('thumb_dip')
            skipped['thumb_dip'] = str(exc)
    return limits, mappings, skipped


def _build_unconstrained_mappings(hand, settings, settings_path):
    """Use confirmed endpoints only; ambiguous anatomical directions stay offline."""
    demonstration = load_store(settings_path)
    if demonstration['enabled']:
        limits = LegacyLimits(hand, settings_path)
        mappings, skipped = build_demo_mappings(hand, settings, settings_path, limits, demonstration)
        direct_flexion = ['thumb_dip']
        # Mid flexion must not bend when only the other fingers change pose.
        # Its own paired samples preserve the operator's straight position.
        independent = ['thumb_mcp']
        if settings.get('thumb_root_hold') is None:
            # The full-hand learned model can move an axis from other fingers'
            # angles. Root axes in independent mode use single-axis mappings.
            independent.extend(ROOT_JOINTS)
            direct_flexion.append('thumb_cmc')
        for joint in independent:
            mappings.pop(joint, None)
            motor = hand.config.joint_to_motor_map.get(joint)
            if joint not in settings['joint_mapping'] or not limits.ready(motor):
                continue
            current = signature(limits, motor)
            pairs = []
            for pose in demonstration['poses']:
                row = pose['joints'].get(joint)
                angles = pose['visual']['angles']
                if row and row.get('signature') == current and joint in angles:
                    pairs.append((angles[joint], row.get('position')))
            try:
                mappings[joint] = DemonstrationMapping(current, pairs)
                skipped.pop(joint, None)
            except ValueError as exc:
                skipped[joint] = f'Thumb axis mapping needs confirmation / {exc}'
        for joint in direct_flexion:
            motor = hand.config.joint_to_motor_map.get(joint)
            if (joint in settings['joint_mapping'] and limits.ready(motor)
                    and set(limits.endpoints[motor]) == {'Inward', 'Outward'}):
                start, span = limits.arc_for(motor, limits.directions)
                low, high = hand.config.joint_roms_dict[joint]
                mappings[joint] = EndpointMapping(motor, start, span, low, high,
                                                  limits.directions[motor] == 'Inward')
                skipped.pop(joint, None)
        return limits, mappings, skipped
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

    def set_mode(self, sid, target_mode):
        # Reacquisition: verify live registers instead of repeating EEPROM setup.
        if (self.bus.read_byte(sid, TORQUE) == 0
                and self.bus.read_byte(sid, MODE) == target_mode
                and self.bus.read_byte(sid, LOCK) == 1):
            return
        self.bus.set_mode(sid, target_mode)

    def write_byte(self, sid, address, value):
        if address == ACCELERATION and self.bus.read_byte(sid, address) == value:
            return
        self.bus.write_byte(sid, address, value)

    def sync_speed(self, ids, speed):
        if ids and speed:
            self.check()
        return self.bus.sync_speed(ids, speed)


class FollowPositionLimits:
    """Additional encoder boundaries for this visual controller only."""
    def __init__(self, limits, settings, mappings):
        self.base = limits
        self.bounds, self.arcs = {}, {}
        configured = settings.get('visual_position_limits_counts', {})
        if not isinstance(configured, dict) or set(configured) - set(settings['joint_mapping']):
            raise ValueError('Invalid visual position limit joints')
        for joint, pair in configured.items():
            if (not isinstance(pair, (list, tuple)) or len(pair) != 2 or
                    any(type(value) is not int for value in pair) or not 0 <= pair[0] < pair[1] < 4096):
                raise ValueError(f'{joint}: visual position limits must be ordered counts in 0..4095')
            if joint not in mappings:
                continue
            mapping = mappings[joint]
            arc = mapping.start, mapping.span
            low = limits.position_offset(pair[0], arc)
            high = low + pair[1] - pair[0]
            low, high = max(limits.MARGIN, low), min(mapping.span - limits.MARGIN, high)
            if low >= high:
                raise ValueError(f'{joint}: visual position limits do not overlap calibrated travel')
            self.bounds[joint] = low, high
            # StepController applies MARGIN itself, so pad its private arc.
            self.arcs[mapping.motor] = ((mapping.start + low - limits.MARGIN) % 4096,
                                       high - low + 2 * limits.MARGIN)

    def __getattr__(self, name):
        return getattr(self.base, name)

    def arc_for(self, motor, directions):
        return self.arcs.get(motor) or self.base.arc_for(motor, directions)


def accept_visual_angles(samples, accepted, threshold):
    """Hold each visual angle until it moves far enough from its accepted value."""
    for joint, value in samples.items():
        if joint not in accepted or abs(value - accepted[joint]) >= threshold:
            accepted[joint] = value
    return accepted


class LegacyFollowBridge(FollowBridge):
    """One bus owner, one original StepController per independently moving motor."""
    poll_interval_s = 0.005
    deadband_counts = 11
    visual_deadband_deg = 5.0
    thumb_tip_visual_deadband_deg = 1.0

    def __init__(self, settings, settings_path):
        super().__init__(settings)
        self.settings_path = Path(settings_path)
        self.controllers = {}
        self.mappings = {}
        self.position_bounds = {}
        self.skipped = {}
        self.feedback = {}
        self.collision_guard = None
        self.demonstration_enabled = False
        self.motor_speed = DEFAULT_ACTION_SPEED
        self.fixed_roots = {}
        self.root_path = None
        self.root_progress = 0.
        self.roots_ready = True
        self.reversal_gate = ReversalGate()
        self._cancelled = lambda: False
        self.finger_path = None
        self._finger_frame = None
        self._finger_angles = {}
        self._accepted_angles = {}
        self._accepted_finger_angles = {}
        self._accepted_thumb_angles = {}
        self._visual = {}
        self._target_timing = {}
        self._reached_ms = {}
        self._record_bytes = None
        self._record_revision = None

    def validate_frame(self, frame, now):
        super().validate_frame(frame, now)
        if self.settings.get('finger_pose_follow') is not None and frame is not self._finger_frame:
            try:
                self._finger_angles = finger_angles(frame.world_landmarks)
            except (ValueError, TypeError) as exc:
                raise TrackingUnavailable(f'Four-finger skeleton temporarily unavailable: {exc}; waiting for a new frame') from exc
            self._finger_frame = frame

    def _check_command(self):
        self.validate_frame(self._frame, monotonic())
        if self._cancelled():
            raise ValueError('Following stopped')
        if self.collision_guard is not None:
            self.collision_guard.check_lease()

    def _record_stamp(self):
        paths = (limit_store_path(self.hand), direction_path(self.hand),
                 self.settings_path.with_name('servo_limits.json'), self.settings_path,
                 mapping_path(self.settings_path), collision_config_path(self.settings_path),
                 demonstration_path(self.settings_path), axis_sample_path(self.settings_path))
        refs = [(self.settings[key], scope)
                for key, scope in (('thumb_root_hold', (*ROOT_JOINTS, *FLEXION_JOINTS)),
                                   ('finger_pose_follow', FLEXION_JOINTS))
                if self.settings.get(key) is not None]
        paths += tuple(reference_path(self.hand, choice) for choice, _ in refs)
        raw = {path: path.read_bytes() if path.exists() else None for path in paths}
        if raw == self._record_bytes:
            return self._record_revision

        def document(path):
            content = raw[path]
            return json.loads(content) if content is not None else {}

        def visual_record(pose, *, learned=False):
            visual = pose.get('visual', {})
            angles = visual.get('angles', {})
            if not learned:
                angles = {joint: angles[joint] for joint in joints if joint in angles}
            rows = pose.get('joints', {})
            return (pose.get('context'), angles, visual.get('spreads') if learned else None,
                    {joint: (rows[joint]['position'], rows[joint]['signature']) for joint in joints if joint in rows})

        joints = set(self.mappings)
        motors = {mapping.motor for mapping in self.mappings.values()}
        if self.collision_guard is not None:
            motors.update(mapping.motor for mapping in self.collision_guard.maps.values())
        limits = LegacyLimits(self.hand, self.settings_path)
        geometry = {mid: (limits.ready(mid), limits.endpoints.get(mid),
                          limits.directions.get(mid), limits.pose_revisions.get(mid)) for mid in motors}
        settings = document(self.settings_path)
        for key in ('show_retarget_preview', 'auto_follow', 'manual_wrist', 'hardware', 'natural_open_reference',
                    'motor_speed_counts_s', 'thumb_motor_speed_counts_s'):
            settings.pop(key, None)
        overrides = {joint: row for joint, row in document(mapping_path(self.settings_path)).items()
                     if joint in joints}
        collision = document(collision_config_path(self.settings_path))
        if collision.get('enabled') is not True:
            collision = None
        examples = document(demonstration_path(self.settings_path))
        demo_revision = ((examples.get('method'),
                          [visual_record(pose, learned=True) for pose in examples['poses']])
                         if examples.get('enabled') else None)
        samples = document(axis_sample_path(self.settings_path))
        axis_revision = {slot: visual_record(pose) for slot, pose in samples.get('poses', {}).items()
                         if joints & pose.get('joints', {}).keys()}
        reference_revision = []
        for choice, scope in refs:
            keys = {str(self.mappings[joint].motor) for joint in scope if joint in joints}
            reference_revision.append([
                {key: (row['position_counts'], row.get('calibration'))
                 for key, row in pose['motors'].items() if key in keys}
                for pose in reference_pair(self.hand, choice)
            ])
        self._record_revision = geometry, settings, overrides, collision, demo_revision, axis_revision, reference_revision
        self._record_bytes = raw
        return self._record_revision

    def arm(self, hand, frame, cancelled=lambda: False):
        if self.hand is not None:
            raise ValueError('Stop following before enabling it again')
        self._record_bytes = None
        self.side = None
        self._accepted_angles.clear()
        self._accepted_finger_angles.clear()
        self._accepted_thumb_angles.clear()
        self._visual.clear()
        self._target_timing.clear()
        self._reached_ms.clear()
        self.validate_frame(frame, monotonic())
        if not hand.is_connected() or hand.motor_client.motor_type != 'sts3215':
            raise ValueError('Connect the STS3215 hand first')
        if frame.side.lower() != hand.config.type:
            raise ValueError('Visual hand side does not match the connected hand')
        limits, mappings, skipped = build_mappings(hand, self.settings, self.settings_path)
        self.finger_path = load_finger_path(hand, self.settings, limits, self.settings_path)
        self.root_path = load_root_path(hand, self.settings, limits)
        self.fixed_roots = self.root_path.targets(0) if self.root_path is not None else {}
        if not mappings:
            raise ValueError('No visual joints are ready. Mark both endpoints and their directions first.')
        self.demonstration_enabled = load_store(self.settings_path)['enabled']
        self.motor_speed = load_action_speed(self.settings_path)
        if self.demonstration_enabled:
            from .collision import readiness
            if readiness(self.settings_path) is not None:
                raise ValueError('Demonstration mapping and measured collision-angle mapping cannot be enabled together')
        self.collision_guard = CollisionGuard.create(self.settings_path, hand, limits)
        if self.collision_guard is not None:
            if self.finger_path is not None:
                raise ValueError('Per-finger pose following and measured collision-angle mapping cannot be enabled together')
            if set(mappings) - set(self.collision_guard.maps):
                raise ValueError('Collision mapping is missing enabled joints. Add measured angles')
            mappings = {j: self.collision_guard.maps[j] for j in mappings}
            if self.root_path is not None:
                # Measured angle coverage may be narrower than marked travel.
                # Validate both endpoints before bus setup, rather than failing
                # or clipping one axis halfway through following the root path.
                for progress in (0., 1.):
                    for joint, position in self.root_path.targets(progress).items():
                        mapping = mappings[joint]
                        try:
                            expected = LegacyLimits.position_offset(position, (mapping.start, mapping.span))
                            actual = mapping.offset(mapping.angle(position))
                            if abs(actual - expected) > 1e-6:
                                raise ValueError('target would be clipped')
                        except ValueError as exc:
                            raise ValueError(f'{joint}: Thumb root path exceeds measured collision-angle coverage') from exc
        motion_limits = FollowPositionLimits(limits, self.settings, mappings)
        self.position_bounds = motion_limits.bounds
        if self.root_path is not None:
            for joint, (low, high) in self.position_bounds.items():
                if joint in ROOT_JOINTS and any(not low <= endpoint[joint] <= high
                                              for endpoint in (self.root_path.open, self.root_path.closed)):
                    raise ValueError(f'{joint}: Linked thumb pose exceeds visual following limits. Adjust the linked pose')
        if self.collision_guard is not None:
            for joint, bounds in self.position_bounds.items():
                mapping = mappings[joint]
                for offset in bounds:
                    if abs(mapping.offset(mapping.angle((mapping.start + offset) % 4096)) - offset) > 1e-6:
                        raise ValueError(f'{joint}: Visual following limits exceed measured collision-angle coverage')
        bus = bus_for(hand, 'vision_follow')
        timeouts = (bus.serial.timeout, getattr(bus.serial, 'write_timeout', None))
        self.hand, self.mappings, self.skipped = hand, mappings, skipped
        self.motor_ids = [m.motor for m in mappings.values()]
        self._cancelled = cancelled
        self._frame = frame
        self.bus = bus
        command_bus = VisualCommandBus(self.bus, self._check_command)
        check_direction = self.settings.get('check_motion_direction', True)
        if type(check_direction) is not bool:
            raise ValueError('check_motion_direction must be boolean')
        self.controllers = {joint: StepController(command_bus, motion_limits, check_direction=check_direction)
                            for joint in mappings}
        self.reversal_gate = ReversalGate()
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
                if self.root_path is not None:
                    self.root_progress = self.root_path.project({j: self.bus.positions[mappings[j].motor] for j in ROOT_JOINTS})
                    self.fixed_roots = self.root_path.targets(self.root_progress)
                if self.collision_guard is not None:
                    _, full_pose = self.collision_guard.read_pose(self.bus)
                    result = self.collision_guard.model.check(full_pose, self.collision_guard.clearance)
                    if not result.safe:
                        raise ValueError('Collision at starting pose: ' + ' / '.join(result.pair))
                    # Zero-speed initialization is shared with the unguarded
                    # path in prepare_tracking(), before taking a fresh frame.
            # Only encoder reads occurred here. prepare_tracking() takes a fresh
            # frame after setup; rechecking the original frame would retry slow
            # startups forever even while the camera is producing fresh frames.
            if cancelled():
                raise ValueError('Following startup cancelled')
            self._stamp = self._record_stamp()
            self.targets, self.feedback = angles, {}
            self.last_time, self.last_sequence = monotonic(), None
            self.side, self.active = frame.side, True
        except Exception:
            self.stop()
            raise

    def prepare_tracking(self, snapshot, cancelled):
        """Finish potentially slow zero-speed setup before consuming a live pose.

        Initializing 16 servos can exceed the frame lease. No nonzero commands
        are sent here. Use fresh camera AND encoder feedback after preparation.
        """
        with self.hand.motor_client._bus_lock:
            for joint, controller in self.controllers.items():
                if cancelled():
                    raise ValueError('Following startup cancelled')
                controller.prepare([self.mappings[joint].motor])
            if self._record_stamp() != self._stamp:
                raise ValueError('Endpoint or mapping settings changed; re-enable following')
            self.targets = {j: m.angle(self.bus.read_position(m.motor))
                            for j, m in self.mappings.items()}
        frame, _ = snapshot()
        self.validate_frame(frame, monotonic())
        if cancelled():
            raise ValueError('Following startup cancelled')
        self._frame = frame
        self.last_time, self.last_sequence = monotonic(), None

    def step(self, frame, now=None):
        if not self.active:
            return
        now = monotonic() if now is None else now
        self.validate_frame(frame, now)
        self._frame = frame
        if not self.hand.is_connected() or self._cancelled():
            raise ValueError('Following stopped or disconnected')
        tip_from_landmarks = ('thumb_dip' in self.mappings and self.settings.get('thumb_tip_straight') is not None
                              and self.collision_guard is None)
        tip_angle = thumb_tip_angle(frame.world_landmarks) if tip_from_landmarks else None
        if tip_from_landmarks and tip_angle is None:
            self._accepted_thumb_angles.clear()
        elapsed = now - self.last_time
        if elapsed >= 1 / self.settings['command_hz']:
            if self._record_stamp() != self._stamp:
                raise ValueError('Endpoint or mapping settings changed; re-enable following')
            if frame.sequence != self.last_sequence:
                # Account for the actual interval between accepted frames. Capping
                # every frame at one command tick artificially slows lower FPS.
                dt = min(elapsed, self.settings['frame_timeout_s'])
                alpha = -math.expm1(-dt / self.settings['smoothing_s'])
                count_budget = dt * self.motor_speed
                model = next((m.model for m in self.mappings.values() if getattr(m, 'model', None) is not None), None)
                angles = accept_visual_angles(frame.targets, self._accepted_angles, self.visual_deadband_deg)
                middle = self.mappings.get('thumb_mcp')
                if isinstance(middle, DemonstrationMapping):
                    value = frame.targets['thumb_mcp']
                    if value <= middle.low_deg or value >= middle.high_deg:
                        # Reaching either taught endpoint must clear a small
                        # residual bend held by the normal visual deadband.
                        angles['thumb_mcp'] = value
                self._visual = {joint: (value, angles[joint]) for joint, value in frame.targets.items()}
                desired = dict(angles)
                if model is not None:
                    desired.update((joint, value) for joint, value in model.targets(angles).items()
                                   if getattr(self.mappings.get(joint), 'model', None) is model)
                if self.finger_path is not None:
                    fingers = accept_visual_angles(self._finger_angles, self._accepted_finger_angles,
                                                   self.visual_deadband_deg)
                    desired.update(self.finger_path.visual_targets(fingers))
                    self._visual.update((joint, (self._finger_angles[joint], fingers[joint]))
                                        for joint in self.finger_path.arcs)
                if tip_from_landmarks:
                    if tip_angle is not None:
                        # Entering the calibrated straight band must not retain
                        # the previous bent target through the visual deadband.
                        if tip_angle <= self.mappings['thumb_dip'].low_deg:
                            self._accepted_thumb_angles['thumb_dip'] = tip_angle
                        accepted = accept_visual_angles({'thumb_dip': tip_angle}, self._accepted_thumb_angles,
                                                        self.thumb_tip_visual_deadband_deg)
                        desired['thumb_dip'] = accepted['thumb_dip']
                    else:
                        desired['thumb_dip'] = self.targets['thumb_dip']
                if self.root_path is not None:
                    progress = self.root_path.progress_for(self.mappings, desired)
                    extent = max(abs(self.root_path.closed[j] - self.root_path.open[j]) for j in ROOT_JOINTS)
                    cap = count_budget / max(extent, 1e-6)
                    self.root_progress += smooth_speed_step(progress - self.root_progress, alpha, cap)
                    self.fixed_roots = self.root_path.targets(self.root_progress)
                for joint, previous in self.targets.items():
                    mapping = self.mappings[joint]
                    angle = (mapping.angle(self.fixed_roots[joint]) if joint in self.fixed_roots else
                             min(mapping.high_deg, max(mapping.low_deg, desired[joint])))
                    if joint in self.fixed_roots:
                        self.targets[joint] = angle
                    else:
                        # Work in calibrated encoder counts: degrees/count differ
                        # by joint and even by segment in measured mappings.
                        offset = mapping.offset(previous)
                        wanted = self.bounded_offset(joint, mapping.offset(angle))
                        change = smooth_speed_step(wanted - offset, alpha, count_budget)
                        self.targets[joint] = angle_at_offset(mapping, offset + change)
                self.last_time, self.last_sequence = now, frame.sequence
        with self.hand.motor_client._bus_lock:
            root_positions = {j: self.bus.read_position(self.mappings[j].motor) for j in self.fixed_roots}
            self.roots_ready = (self.root_path is None or
                                self.root_path.contains(root_positions, self.deadband_counts))
            collision_positions = None
            collision_speed = None
            if self.collision_guard is not None:
                for joint in self.position_bounds:
                    mapping = self.mappings[joint]
                    target = self.bounded_offset(joint, mapping.offset(self.targets[joint]))
                    self.targets[joint] = angle_at_offset(mapping, target)
                # No motor keeps driving during the full pose read/check batch.
                for controller in self.controllers.values():
                    controller.halt()
                collision_positions, full_pose = self.collision_guard.read_pose(self.bus)
                collision_speed = self.collision_guard.decide(full_pose, self.targets)
                if not collision_speed:
                    self.targets = {j: full_pose[j] for j in self.targets}
                    for joint in self.controllers:
                        self.reversal_gate.reset(joint)
                    self._target_timing.clear()
                    for sample in self.feedback.values():
                        sample.update(moving=False, reversal_wait=False, collision_paused=True, target_wait_ms=None)
                    return
            for joint, controller in self.controllers.items():
                # Serial reads can block: recheck the frame and cancellation
                # before each motor, rather than sending an entire stale batch.
                self.validate_frame(frame, monotonic())
                if self._cancelled():
                    raise ValueError('Following stopped')
                mapping = self.mappings[joint]
                held = bool(self.fixed_roots and not self.roots_ready and joint not in self.fixed_roots)
                local_tip = tip_from_landmarks and joint == 'thumb_dip'
                missing_tip = local_tip and tip_angle is None
                paused = held or missing_tip
                if paused:
                    controller.halt()
                controller.poll()
                position = (collision_positions[joint] if collision_positions is not None else
                            self.bus.positions[mapping.motor] if mapping.motor in controller.active
                            else self.bus.read_position(mapping.motor))
                offset = LegacyLimits.position_offset(position, (mapping.start, mapping.span))
                controller.limits.distance_to_limit(position, 1, (mapping.start, mapping.span))
                if paused:
                    self.targets[joint] = mapping.angle(position)
                target = offset if missing_tip else mapping.offset(self.targets[joint])
                target = self.bounded_offset(joint, target)
                error = target - offset
                # A joint starting outside this narrower visual range must
                # enter it, rather than stop just outside on the usual deadband.
                outside_visual_range = offset != self.bounded_offset(joint, offset)
                tolerance = 0 if outside_visual_range else self.deadband_counts
                sign = 1 if error > 0 or (error == 0 and target >= mapping.span - mapping.margin) else -1
                motion_arc = controller.limits.arc_for(mapping.motor, controller.directions)
                blocked = controller.limits.distance_to_limit(position, sign, motion_arc) <= controller.limits.MARGIN
                reversal_wait = False
                if paused or abs(error) <= tolerance or blocked:
                    controller.halt()
                    self.reversal_gate.reset(joint)
                else:
                    if controller.active and controller.direction != sign:
                        controller.halt()
                    if not controller.active:
                        reversal_wait = not self.reversal_gate.ready(joint, sign, controller.direction,
                            controller.started > 0, offset, monotonic())
                        if not reversal_wait:
                            self.validate_frame(frame, monotonic())
                            if self._cancelled():
                                raise ValueError('Following stopped')
                            # Preserve endpoint handling; guarded mode caps motor speed.
                            speed = self.motor_speed
                            if collision_speed is not None:
                                speed = min(speed, collision_speed)
                            if speed > 300 and abs(error) <= target_brake_distance(speed):
                                speed = 60
                            controller.start([mapping.motor], sign, continuous=True, speed=speed)
                    elif mapping.motor not in controller.slowed:
                        speed = min(self.motor_speed, collision_speed) if collision_speed is not None else self.motor_speed
                        brake = target_brake_distance(speed)
                        # Hysteresis avoids toggling around the approach boundary.
                        # A moving target can pull away again after braking.
                        if speed > 300 and abs(error) <= brake + (self.deadband_counts if controller.speed == 60 else 0):
                            speed = 60
                        distance = controller.limits.distance_to_limit(position, sign, motion_arc)
                        if distance < controller.limits.MARGIN + speed * .5 + 5:
                            controller.slowed.add(mapping.motor)
                            speed = min(30, speed)
                        if controller.speed != speed:
                            controller.speed = speed
                            controller.bus.sync_speed([mapping.motor], speed * sign)
                target_counts = round(mapping.start + target) % 4096
                sampled = monotonic()
                reached = abs(error) <= tolerance
                timing = self._target_timing.get(joint)
                if paused or blocked or reversal_wait:
                    self._target_timing.pop(joint, None)
                    pending_since = None
                elif timing is None or timing[0] != target_counts:
                    pending_since = None if reached else sampled
                    self._target_timing[joint] = (target_counts, pending_since)
                else:
                    _, pending_since = timing
                    if pending_since is not None and reached:
                        self._reached_ms[joint] = (sampled - pending_since) * 1000
                        pending_since = None
                        self._target_timing[joint] = (target_counts, None)
                raw, accepted = self._visual.get(joint, (None, None))
                if local_tip:
                    raw, accepted = tip_angle, self._accepted_thumb_angles.get(joint)
                self.feedback[joint] = dict(position_counts=position, target_counts=target_counts,
                    remaining_counts=error,
                    command_speed_counts_s=(min(30, controller.speed) if mapping.motor in controller.slowed
                                             else controller.speed) * controller.direction if controller.active else 0,
                    endpoint_slowed=mapping.motor in controller.slowed,
                    straight_target_counts=(self.settings['thumb_tip_straight']['position_counts'] if local_tip else None),
                    straight_band_deg=mapping.low_deg if local_tip else None,
                    visual_deg=raw, accepted_deg=accepted, filtered_deg=self.targets[joint],
                    retarget_deg=frame.targets[joint] if local_tip else None,
                    missing_tip=missing_tip,
                    filtered_motor_axis=(joint in self.fixed_roots or
                                         (self.finger_path is not None and joint in self.finger_path.arcs)),
                    processing_ms=frame.processing_ms,
                    frame_age_ms=(sampled - frame.timestamp) * 1000,
                    target_wait_ms=None if pending_since is None else (sampled - pending_since) * 1000,
                    reached_ms=self._reached_ms.get(joint),
                    limit_direction=sign if blocked else None,
                    held_for_thumb=held,
                    reversal_wait=reversal_wait,
                    fixed_root=joint in self.fixed_roots,
                    moving=bool(controller.active))

    def bounded_offset(self, joint, offset):
        bounds = self.position_bounds.get(joint)
        return offset if bounds is None else max(bounds[0], min(bounds[1], offset))

    @property
    def status(self):
        motors = ', '.join(str(mid) for mid in self.motor_ids)
        limited = [str(self.mappings[j].motor) for j, sample in self.feedback.items() if sample['limit_direction']]
        reversing = [str(self.mappings[j].motor) for j, sample in self.feedback.items() if sample.get('reversal_wait')]
        return ('Following / Legacy controller / Motors ' + motors
                + (' / Demonstration calibration mapping' if self.demonstration_enabled else '')
                + (' / Independent four-finger skeleton following' if self.finger_path is not None else '')
                + f' / Motion speed {self.motor_speed} counts/s'
                + ((' / Thumb root path constraint: ' if self.roots_ready else ' / Waiting for thumb root: ') +
                   ', '.join(f'{self.mappings[j].motor}={v}' for j, v in self.fixed_roots.items())
                   if self.fixed_roots else '')
                + (f' / {len(self.skipped)} joints excluded' if self.skipped else '')
                + (' / Waiting for reversal to settle: ' + ', '.join(reversing) if reversing else '')
                + (' / ' + self.collision_guard.message if self.collision_guard is not None else '')
                + (' / Limit reached: ' + ', '.join(limited) if limited else ''))

    def pause_tracking(self):
        """Stop every velocity now, retaining setup only for the visual lease."""
        if not self.hand.is_connected() or self._cancelled():
            raise ValueError('Following stopped or disconnected')
        with self.hand.motor_client._bus_lock:
            self.bus.sync_speed(self.motor_ids, 0)
            for controller in self.controllers.values():
                controller.active.clear()
                controller.continuous = False
        # The first recovered frame must replace the old target before motion.
        self.last_sequence = None
        self.last_time = monotonic() - 1 / self.settings['command_hz']

    def stop(self):
        self.active = False
        if self.hand is None:
            return
        errors = []
        with self.hand.motor_client._bus_lock:
            for controller in self.controllers.values():
                try:
                    controller.stop()
                except Exception as exc:
                    errors.append(str(exc))
            if not errors:
                self.bus.serial.timeout, self.bus.serial.write_timeout = self._timeouts
        if errors:
            raise RuntimeError('Legacy stop not confirmed: ' + '; '.join(errors))
        self.hand = None


class LegacyFollowWorker(FollowWorker):
    def __init__(self, tracker, settings, settings_path, *, ui_timeout_s=0.35):
        self._diagnostic_path = Path(settings_path).parent / '.cache' / 'vision_follow_live.json'
        self._diagnostic_next = 0
        self._diagnostic_phase = None
        from .diagnostics import FollowDiagnostics
        self._diagnostics = FollowDiagnostics(self._diagnostic_path)
        try:
            super().__init__(tracker, settings, ui_timeout_s=ui_timeout_s,
                             bridge=LegacyFollowBridge(settings, settings_path))
        except Exception:
            self._diagnostics.close()
            raise

    def _set_status(self, message):
        super()._set_status(message)
        now = monotonic()
        phase, feedback = self.control_snapshot()
        if now < self._diagnostic_next and phase == self._diagnostic_phase:
            return
        self._diagnostic_next = now + .1
        self._diagnostic_phase = phase
        motor_faults = {joint: dict(controller.last_fault)
                        for joint, controller in self.bridge.controllers.items()
                        if controller.last_fault is not None}
        frame, tracking_message = self.tracker.snapshot()
        record = dict(monotonic_s=now, phase=phase, message=message,
                          feedback=feedback, motor_faults=motor_faults, loop_ms=self.loop_ms,
                          start_count=self.start_count, last_tracking_pause=self.last_tracking_pause,
                          resume_count=self.resume_count, tracking_message=tracking_message,
                          target_available=frame is not None and frame.targets is not None,
                          confidence=None if frame is None else frame.confidence,
                          frame_sequence=None if frame is None else frame.sequence,
                          frame_age_ms=None if frame is None else (now - frame.timestamp) * 1000,
                          processing_ms=None if frame is None else frame.processing_ms,
                          timings_ms=None if frame is None else frame.timings_ms)
        self._diagnostics.submit(record)

    def close(self):
        try:
            super().close()
        finally:
            self._diagnostics.close()
