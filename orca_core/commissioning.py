"""Supervised raw-count commissioning, independent of joint-space calibration."""
import copy
from dataclasses import dataclass, replace
from datetime import datetime, timezone
import json
import logging
import math
from pathlib import Path
import queue
import threading

from .hardware.sts3215_client import RAD_PER_COUNT
from .maintenance.calibration_routine import persist_calibration
from .utils.timing import monotonic
from .utils.record_labels import direction_label, joint_label
from .manual_limits import arc_for


@dataclass(frozen=True)
class CommissioningCaps:
    # Starting budgets for supervised trials, not measured protection profiles.
    torque_raw: int | None = None
    speed_counts_s: int = 60
    step_counts: int = 11
    current_ma: int = 150

    def __post_init__(self):
        for name, high in (('torque_raw', 200), ('speed_counts_s', 100),
                           ('step_counts', 32), ('current_ma', 1000)):
            value = getattr(self, name)
            if name == 'torque_raw' and value is None:
                continue
            if type(value) is not int or not 1 <= value <= high:
                raise ValueError(f'{name} must be an integer in 1..{high}')


def limit_store_path(hand):
    return Path(hand.config.calibration_path).with_name('commissioning_limits.json')


def read_limit_store(hand):
    path = limit_store_path(hand)
    return json.loads(path.read_text(encoding='utf-8')) if path.exists() else {'schema_version': 1, 'motors': {}}


def write_json_atomic(path, data):
    path = Path(path)
    temporary = path.with_name(path.name + '.tmp')
    temporary.write_text(json.dumps(data, indent=2, allow_nan=False) + '\n', encoding='utf-8')
    temporary.replace(path)


def check_motor_faults(client, motor_id):
    faults = client.load_faults
    blocked = {mid: fault for mid, fault in faults.items()
               if mid == motor_id or not fault.torque_off_acknowledged}
    if blocked:
        details = '; '.join(f'Motor {mid}: {fault.reason} / torque '
                            + ('released' if fault.torque_off_acknowledged else 'release unconfirmed')
                            for mid, fault in sorted(blocked.items()))
        raise ValueError(f'Protection is latched / {details}. Inspect the affected motor and reconnect.')


def record_failure(session, error):
    logging.getLogger(__name__).error('Motor %s control failed: %s', session.mid, error)
    try:
        path = Path(session.hand.config.calibration_path).with_name('commissioning_errors.jsonl')
        record = dict(timestamp_utc=datetime.now(timezone.utc).isoformat(),
                      joint=session.joint, motor=session.mid, error=str(error),
                      trial_bounds=[session.low, session.high], temporary_caps=vars(session.caps),
                      target_counts=session.target, sample=session.sample,
                      register_trace=list(getattr(session.client, 'register_trace', ())),
                      faults={str(mid): dict(reason=fault.reason, torque_off_acknowledged=fault.torque_off_acknowledged)
                              for mid, fault in session.client.load_faults.items()})
        with path.open('a', encoding='utf-8') as stream:
            stream.write(json.dumps(record, allow_nan=False) + '\n')
    except Exception:
        logging.getLogger(__name__).exception('Cannot save motor diagnostic')


def recorded_endpoints(hand, joint, settings_path):
    """Read original measurements without turning shaft angles into joint angles."""
    if settings_path is None:
        return None
    settings_path = Path(settings_path)
    debug_path = settings_path.with_name('servo_debug.json')
    if not debug_path.exists():
        return None
    debug = json.loads(debug_path.read_text(encoding='utf-8'))
    source = settings_path.parent / debug['limits_file']
    records = json.loads(source.read_text(encoding='utf-8'))
    mid = hand.config.joint_to_motor_map[joint]
    for motor in records['motors']:
        if int(motor['id']) == mid:
            points = sorted(motor['endpoints'], key=lambda point: point['position_counts'])
            if len(points) != 2:
                raise ValueError(f'Motor {mid} needs exactly two recorded endpoints')
            return {side: dict(position_counts=point['position_counts'],
                               timestamp_utc=point.get('timestamp'), current_ma=None,
                               speed_counts_s=None, source='original_record',
                               direction=direction_label(point['direction']),
                               joint_description=joint_label(motor['joint_description']))
                    for side, point in zip(('lower', 'upper'), points)}
    return None


def initial_trial_bounds(hand, joint, settings_path):
    """Maximum recorded endpoints, never the inset production soft limits."""
    mid = hand.config.joint_to_motor_map[joint]
    saved = read_limit_store(hand)['motors'].get(str(mid))
    if saved and saved.get('observed_counts'):
        return saved['observed_counts']
    if saved and saved.get('trial_counts'):
        return saved['trial_counts']
    endpoints = recorded_endpoints(hand, joint, settings_path)
    return [endpoints[side]['position_counts'] for side in ('lower', 'upper')] if endpoints else ['', '']


def calibration_trial_bounds(hand, joint, settings_path, position):
    """Reuse real endpoints; derive an unmeasured trial from fresh feedback."""
    if not math.isfinite(position) or not 0 <= position <= 4095:
        raise ValueError('Cannot prepare calibration without a valid current position')
    mid = hand.config.joint_to_motor_map[joint]
    saved = read_limit_store(hand)['motors'].get(str(mid), {})
    if saved.get('observed_counts'):
        return saved['observed_counts']
    original = recorded_endpoints(hand, joint, settings_path)
    if original:
        return [original[side]['position_counts'] for side in ('lower', 'upper')]
    pending = saved.get('pending_endpoints', {})
    if mid == 1:
        if 'lower' in pending:
            low = pending['lower']['position_counts']
            bounds = [low, min(4095, low + 2048)]
        elif 'upper' in pending:
            high = pending['upper']['position_counts']
            bounds = [max(0, high - 2048), high]
        else:
            low = min(2047, max(0, round(position) - 1024))
            bounds = [low, low + 2048]
    else:
        bounds = [pending.get('lower', {}).get('position_counts', 0),
                  pending.get('upper', {}).get('position_counts', 4095)]
    if not bounds[0] <= position <= bounds[1]:
        raise ValueError(f'Current position {position:.0f} conflicts with a saved endpoint; check the motor position and record before moving')
    return bounds


class CommissioningSession:
    """One motor, one measured velocity step, then zero speed and torque off."""

    def __init__(self, hand, joint, bounds, caps, allow_mode_change=False, settings_path=None):
        self.hand, self.client, self.joint = hand, hand.motor_client, joint
        self.mid = hand.config.joint_to_motor_map[joint]
        self.caps = caps
        self.low, self.high = bounds
        if any(type(v) is not int for v in bounds) or not 0 <= self.low < self.high <= 4095:
            raise ValueError('Enter a non-wrapping raw count interval in 0..4095')
        if self.mid == 1 and self.high - self.low > 2048:
            raise ValueError('Wrist trial range cannot exceed half a turn')
        if self.client.motor_type != 'sts3215':
            raise ValueError('Commissioning supports STS3215 only')
        check_motor_faults(self.client, self.mid)
        self.allow_mode_change = allow_mode_change
        self.ready = False
        self.target = None
        self.started = 0.0
        self.high_since = None
        self.sample = None
        self.captures = {}
        self.endpoints = {}
        self.settings_path = Path(settings_path) if settings_path else None
        self.limits_saved = False
        self.soft_bounds = None
        self.limits_source = None
        self.move_origin = None
        self.move_previous = None
        self.move_delta = 0.0
        self.move_sign = 0
        self.continuous = False
        self.hold_speed = 180
        self._hold_progress = 0.0
        self._sent_speed = 0
        self.endpoint_editing = False
        self.manual_arc = None
        saved = read_limit_store(hand)['motors'].get(str(self.mid))
        if saved and saved.get('joint') == joint and saved.get('observed_counts') == list(bounds):
            consistent = self.settings_path is None or json.loads(self.settings_path.read_text(encoding='utf-8'))['hardware']['position_limits_counts'].get(str(self.mid)) == saved['soft_limits_counts']
            self.endpoints = saved['endpoints']
            if consistent:
                self.limits_saved = True
                self.soft_bounds = saved['soft_limits_counts']
                self.limits_source = 'measured'
        elif not (saved or {}).get('observed_counts') and self.settings_path:
            endpoints = recorded_endpoints(hand, joint, self.settings_path)
            if endpoints and [endpoints[side]['position_counts'] for side in ('lower', 'upper')] == list(bounds):
                hardware = json.loads(self.settings_path.read_text(encoding='utf-8'))['hardware']
                soft = hardware.get('position_limits_counts', {}).get(str(self.mid))
                if soft and len(soft) == 2 and all(type(v) is int for v in soft) and self.low < soft[0] < soft[1] < self.high:
                    self.endpoints, self.soft_bounds = endpoints, soft
                    self.limits_saved, self.limits_source = True, 'original_record'
        if saved and saved.get('pending_endpoints'):
            self.endpoints.update(copy.deepcopy(saved['pending_endpoints']))
            self.limits_saved, self.soft_bounds, self.limits_source = False, None, None
        if self.mid != 1 and self.limits_source == 'original_record':
            self.manual_arc = arc_for(hand, self.mid, self.endpoints)

    def release(self):
        with self.client._bus_lock:
            # Always attempt torque release even when the zero-speed write fails.
            try:
                self.client.write_manual_velocity(self.mid, 0)
            except Exception:
                logging.getLogger(__name__).exception('Motor %s zero-speed write failed', self.mid)
            if self.client.set_torque_enabled([self.mid], False, retries=1) or not self.client._load_torque_is_off(self.mid):
                self.client._latch_load_fault(self.mid, 'commissioning_release_failed', monotonic())
                self.client._enforce_load_faults()
                raise RuntimeError('Torque release not confirmed; motor locked. Check power and communication.')
            fault = self.client._load_faults.get(self.mid)
            if fault is not None:
                # Keep the fault latched, but acknowledge verified release so
                # this motor no longer blocks unrelated healthy motors.
                self.client._load_faults[self.mid] = replace(fault, torque_off_acknowledged=True)
            self.target = None
            self.continuous = False
            self._sent_speed = 0

    def fault(self, reason):
        self.ready = False
        with self.client._bus_lock:
            self.client._latch_load_fault(self.mid, 'commissioning_' + reason, monotonic())
            self.client._enforce_load_faults()
        sample = self.sample or {}
        detail = f"position={sample.get('position_counts')}, current={sample.get('current_ma')} mA, target={self.target}"
        raise RuntimeError(f'Motor {self.mid} stopped and locked: {reason} ({detail}). Inspect the joint and reconnect.')

    def read(self):
        with self.client._bus_lock:
            begin = monotonic()
            try:
                count, speed, current = self.client.read_commissioning_feedback(self.mid)
            except Exception as exc:
                self.fault(f'invalid_feedback: {exc}')
            if monotonic() - begin > 0.35:
                self.fault('invalid_feedback')
            if not all(math.isfinite(v) for v in (count, current, speed)):
                self.fault('invalid_feedback')
            # Mode 1 may report signed/multi-turn position; use single-turn
            # coordinates and integrate successive deltas like the original UI.
            count %= 4096
            now = monotonic()
            self.sample = dict(position_counts=round(count), current_ma=float(current),
                               speed_counts_s=float(speed), timestamp_utc=datetime.now(timezone.utc).isoformat())
            check_motor_faults(self.client, self.mid)
            if abs(current) >= self.caps.current_ma:
                self.fault('current_cutoff')
            self.high_since = (self.high_since or now) if abs(current) >= self.caps.current_ma * 0.7 else None
            if self.high_since is not None and now - self.high_since >= 0.2:
                self.fault('sustained_current')
            return count

    def prepare(self, release_all=True):
        with self.client._bus_lock:
            # Other motors must not keep holding an old teleoperation target.
            if release_all and self.client.set_torque_enabled(self.client.motor_ids, False):
                raise RuntimeError('Cannot release all motors before commissioning')
            before = self.read()
            if not self.position_allowed(before):
                raise ValueError(f'Motor {self.mid}: current position {before:.0f} is outside recorded limits {self.low}..{self.high}. No movement or mode change sent. Verify the encoder reference and endpoint records for this motor.')
            self.client.prepare_manual_velocity(self.mid, self.allow_mode_change)
            after = self.read()
            if abs(after - before) > 4:
                raise ValueError(f'Position changed during setup ({before:.0f} -> {after:.0f}); torque remains off. Select this motor again to read its new position before retrying.')
            if not self.position_allowed(after):
                raise ValueError(f'Current position {after:.0f} is outside {self.low}..{self.high}; verify the trial interval')
            self.ready = True

    def position_allowed(self, position):
        return self.manual_arc.contains(position) if self.manual_arc else self.low <= position <= self.high

    def allowed_move(self, origin, target, tolerance=0):
        if self.manual_arc:
            arc = replace(self.manual_arc, margin=0) if self.endpoint_editing and self.manual_arc.positive else self.manual_arc
            return arc.allows(origin, target, tolerance)
        if not self.low - tolerance <= target <= self.high + tolerance:
            return False
        if self.endpoint_editing or not self.limits_saved:
            return True
        low, high = self.soft_bounds
        if origin < low:
            return origin - tolerance <= target <= high + tolerance
        if origin > high:
            return low - tolerance <= target <= origin + tolerance
        return low - tolerance <= target <= high + tolerance

    def step(self, sign, cancelled=lambda: False):
        if not self.ready or self.target is not None or sign not in (-1, 1):
            raise ValueError('Wait for the current step or start commissioning first')
        with self.client._bus_lock:
            if cancelled():
                return
            current = self.read()
            if not self.position_allowed(current):
                self.fault('outside_trial_limits')
            target = round(current) + sign * self.caps.step_counts
            if not self.allowed_move(current, target):
                raise ValueError('Trial boundary reached; no movement sent')
            existing_low, existing_high = self.client._position_limits_counts[self.mid]
            if self.manual_arc is None and (not existing_low <= current <= existing_high or not existing_low <= target <= existing_high):
                raise ValueError('Existing motor soft limits reject this step')
            try:
                if self.caps.torque_raw is not None:
                    self.client.write_torque_limit([self.mid], [self.caps.torque_raw])
                self.client.write_manual_velocity(self.mid, 0)
                self.client.verify_manual_velocity(self.mid, 0)
                if cancelled():
                    self.release()
                    return
                if self.client.set_torque_enabled([self.mid], True, retries=0):
                    self.fault('torque_enable_failed')
                if cancelled():
                    self.release()
                    return
                self.target, self.started = target % 4096, monotonic()
                self.move_origin = current
                self.move_previous, self.move_delta, self.move_sign = current, 0.0, sign
                self.client.write_manual_velocity(self.mid, sign * self.caps.speed_counts_s)
                self._sent_speed = sign * self.caps.speed_counts_s
                self.client.verify_manual_velocity(self.mid, sign * self.caps.speed_counts_s)
            except Exception:
                self.release()
                raise

    def start_hold(self, sign, speed=180, cancelled=lambda: False):
        if type(speed) is not int or not 30 <= speed <= 300:
            raise ValueError('Hold speed must be an integer in 30..300 counts/s')
        if cancelled():
            return
        if self.target is None:
            self.step(sign, cancelled)
        if cancelled():
            self.release()
            return
        if self.target is None or sign != self.move_sign:
            raise ValueError('Release the current direction before reversing')
        self.continuous = True
        self.hold_speed = speed
        self._hold_progress = self.move_delta
        self.started = monotonic()

    def tick(self, cancelled=lambda: False):
        count = self.read()
        if cancelled():
            self.release()
            return
        origin = self.move_previous if self.continuous else self.move_origin
        if self.target is not None and not self.allowed_move(origin, count, tolerance=2):
            self.fault('outside_trial_limits')
        if self.target is not None:
            delta = (count - self.move_previous + 2048) % 4096 - 2048
            self.move_delta += delta
            self.move_previous = count
            if self.move_delta * self.move_sign < -3 or delta * self.move_sign < -3:
                self.fault('unexpected_movement_direction')
            if self.continuous:
                if (self.move_delta - self._hold_progress) * self.move_sign >= 3:
                    self.started = monotonic()
                    self._hold_progress = self.move_delta
                if not self.allowed_move(count, count + self.move_sign * 3):
                    self.release()
                    return
                lookahead = max(11, math.ceil(self.hold_speed * 0.5 + 5))
                speed = self.hold_speed if self.allowed_move(count, count + self.move_sign * lookahead) else 30
                if self._sent_speed != self.move_sign * speed:
                    if cancelled():
                        self.release()
                        return
                    self.client.write_manual_velocity(self.mid, self.move_sign * speed)
                    self._sent_speed = self.move_sign * speed
                self.target = (round(count) + self.move_sign * 11) % 4096
                if monotonic() - self.started > 2.0:
                    self.fault('hold_timeout_or_stall')
            elif self.move_delta * self.move_sign >= self.caps.step_counts:
                self.release()
            elif monotonic() - self.started > 2.0:
                self.fault('step_timeout_or_stall')

    def capture(self, slot, angle):
        if not self.limits_saved:
            raise ValueError('First record both maximum endpoints and save their inward margins')
        if self.target is not None or slot not in ('A', 'B') or not math.isfinite(angle):
            raise ValueError('Wait for the step to finish and enter a finite joint angle')
        self.read()
        if abs(self.sample['speed_counts_s']) > 5:
            raise ValueError('Wait for the joint to settle before capturing a pose')
        self.captures[slot] = dict(self.sample, joint_angle_deg=float(angle))
        self.release()

    def record_endpoint(self, side):
        if side not in ('lower', 'upper') or self.target is not None:
            raise ValueError('Stop moving before recording a maximum endpoint')
        self.read()
        if abs(self.sample['speed_counts_s']) > 5:
            raise ValueError('Wait for the joint to settle before recording an endpoint')
        self.endpoints[side] = dict(self.sample)
        self.limits_saved = False
        self.limits_source = None
        self.soft_bounds = None
        self.captures.clear()
        self.release()

    def save_limits(self, margin):
        self.release()
        if set(self.endpoints) != {'lower', 'upper'}:
            raise ValueError('Record both maximum endpoints first; no joint angles are needed')
        low, high = [self.endpoints[side]['position_counts'] for side in ('lower', 'upper')]
        if not self.low <= low < high <= self.high:
            raise ValueError('Endpoints must increase in the same non-wrapping count interval; recheck direction and zero crossing')
        if self.mid == 1 and high - low > 2048:
            raise ValueError('Wrist endpoints cannot span more than half a turn')
        if type(margin) is not int or margin < 1 or low + margin >= high - margin:
            raise ValueError('Choose a positive inward margin smaller than half the measured span')
        store = read_limit_store(self.hand)
        soft = [low + margin, high - margin]
        store['motors'][str(self.mid)] = dict(joint=self.joint, observed_counts=[low, high],
            margin_counts=margin, soft_limits_counts=soft, endpoints=self.endpoints, coordinates_confirmed=True)
        write_json_atomic(limit_store_path(self.hand), store)
        if self.settings_path:
            settings = json.loads(self.settings_path.read_text(encoding='utf-8'))
            hardware = settings['hardware']
            hardware['confirmed'] = False
            hardware['position_limits_counts'][str(self.mid)] = soft
            imported = hardware.get('legacy_limit_import')
            if imported:
                verified = set(imported.get('verified_motor_ids', [])) | {self.mid}
                imported['verified_motor_ids'] = sorted(verified)
                imported['coordinates_confirmed'] = set(imported['motor_ids']) <= verified
            write_json_atomic(self.settings_path, settings)
        self.limits_saved, self.soft_bounds = True, soft
        self.limits_source = 'measured'
        self.low, self.high = low, high
        # New endpoint calibration starts a new angle-mapping stage for this
        # joint. Other joints and their measurements remain intact.
        with self.hand._motor_lock:
            result = copy.deepcopy(self.hand.calibration)
            result.motor_limits_dict[self.mid] = [None, None]
            result.joint_to_motor_ratios_dict[self.mid] = 0.0
            result.joint_roms_measured_dict.pop(self.joint, None)
            result.motor_travel_measured_dict.pop(self.joint, None)
            result = replace(result, calibrated=False, wrist_calibrated=False if self.mid == 1 else result.wrist_calibrated)
            persist_calibration(self.hand.config.calibration_path, result=result, include_encoder=True)
            self.hand.calibration = result
            self.hand._wrap_offsets_dict = None
        self.captures.clear()

    def mark_endpoint(self, side, description, direction, note, margin):
        """Persist a labelled fresh sample; apply a valid pair to motion limits."""
        if not description.strip() or not direction.strip():
            raise ValueError('Enter the joint name and movement direction')
        if any(len(value) > 300 for value in (description, direction, note)):
            raise ValueError('Keep each label or note within 300 characters')
        self.record_endpoint(side)
        self.endpoints[side].update(joint_description=description.strip(), direction=direction.strip(),
                                    note=note.strip(), source='operator_mark')
        store = read_limit_store(self.hand)
        entry = store['motors'].setdefault(str(self.mid), {'joint': self.joint})
        entry.update(pending_endpoints=copy.deepcopy(self.endpoints), trial_counts=[self.low, self.high])
        write_json_atomic(limit_store_path(self.hand), store)
        if self.settings_path:
            settings = json.loads(self.settings_path.read_text(encoding='utf-8'))
            settings['hardware']['confirmed'] = False
            write_json_atomic(self.settings_path, settings)
        history = Path(self.hand.config.calibration_path).with_name('commissioning_samples.jsonl')
        with history.open('a', encoding='utf-8') as stream:
            stream.write(json.dumps(dict(kind='limit_mark', motor=self.mid, joint=self.joint,
                                        endpoint=side, sample=self.endpoints[side]), allow_nan=False) + '\n')
        if set(self.endpoints) == {'lower', 'upper'}:
            if margin is None:
                span = self.endpoints['upper']['position_counts'] - self.endpoints['lower']['position_counts']
                if span < 3:
                    raise ValueError('Endpoints must be distinct and ordered; move to the other endpoint before marking it')
                margin = min(35, max(1, (span - 1) // 4))
            self.save_limits(margin)

    def save(self):
        """Persist only this joint's two-point map; never authorize normal motion."""
        self.release()
        if not self.limits_saved:
            raise ValueError('Save verified maximum endpoints and soft limits before angle calibration')
        if set(self.captures) != {'A', 'B'}:
            raise ValueError('Capture two distinct joint poses first')
        first, second = sorted(self.captures.values(), key=lambda v: v['joint_angle_deg'])
        low_deg, high_deg = first['joint_angle_deg'], second['joint_angle_deg']
        a, b = first['position_counts'], second['position_counts']
        if high_deg - low_deg < 1 or abs(b - a) < 8 or not -180 <= low_deg < high_deg <= 180:
            raise ValueError('Use distinct measured angles in -180..180 and positions at least 8 counts apart')
        if self.mid == 1 and (abs(b - a) > 2048 or high_deg - low_deg > 180):
            raise ValueError('Wrist calibration cannot exceed half a turn')
        if not all(self.soft_bounds[0] <= count <= self.soft_bounds[1] for count in (a, b)):
            raise ValueError('Angle calibration poses must remain inside the saved soft limits')
        if self.hand.rom_frame != 'anchor':
            raise ValueError('Two-pose commissioning currently requires the anchor ROM frame')
        with self.hand._motor_lock:
            result = copy.deepcopy(self.hand.calibration)
            points = [a, b]
            if self.hand.config.joint_inversion_dict.get(self.joint, False):
                points.reverse()
            result.motor_limits_dict[self.mid] = [v * RAD_PER_COUNT for v in points]
            result.joint_to_motor_ratios_dict[self.mid] = (points[1] - points[0]) * RAD_PER_COUNT / (high_deg - low_deg)
            result.joint_roms_measured_dict[self.joint] = [low_deg, high_deg]
            result.motor_travel_measured_dict[self.joint] = abs(b - a) * 360 / 4096
            complete = all(all(v is not None for v in pair) for pair in result.motor_limits_dict.values()) and all(result.joint_to_motor_ratios_dict.values())
            result = replace(result, calibrated=bool(complete), wrist_calibrated=result.wrist_calibrated or self.mid == 1)
            # Persist samples first, so a failed calibration write still has provenance.
            path = Path(self.hand.config.calibration_path).with_name('commissioning_samples.jsonl')
            record = dict(joint=self.joint, motor=self.mid, captures=self.captures,
                          trial_bounds=[self.low, self.high], temporary_caps=vars(self.caps))
            with path.open('a', encoding='utf-8') as stream:
                stream.write(json.dumps(record, allow_nan=False) + '\n')
            persist_calibration(self.hand.config.calibration_path, result=result, include_encoder=True)
            self.hand.calibration = result
            self.hand._wrap_offsets_dict = None
            if self.mid == 1 and self.settings_path:
                settings = json.loads(self.settings_path.read_text(encoding='utf-8'))
                settings['manual_wrist'] = {'confirmed': True, 'joint_limits_deg': [low_deg, high_deg]}
                settings['hardware']['confirmed'] = False
                write_json_atomic(self.settings_path, settings)


class CommissioningWorker:
    """Serial owner with a UI lease and no backlog of movement commands."""

    def __init__(self, session):
        self.session = session
        self._stop = threading.Event()
        self._lock = threading.Lock()
        self._queue = queue.Queue(maxsize=1)
        self._heartbeat = monotonic()
        self._message = 'Preparing selected motor; torque off...'
        self._ready = False
        self._pending = False
        self._sample = None
        self._release_confirmed = False
        self._thread = threading.Thread(target=self._run, daemon=True, name='orca-commissioning')
        self._thread.start()

    @property
    def finished_safely(self):
        """A failed or stopped worker can be dismissed only after verified release."""
        return not self._thread.is_alive() and self._release_confirmed

    def _record_failure(self, error):
        record_failure(self.session, error)

    def heartbeat(self):
        with self._lock:
            self._heartbeat = monotonic()

    def snapshot(self):
        with self._lock:
            return self._message, self._ready and not self._pending, copy.deepcopy(self._sample)

    def submit(self, action, value=None):
        with self._lock:
            if not self._ready or self._pending or self._stop.is_set():
                return False
            self._pending = True
            self._queue.put_nowait((action, value))
            return True

    def _run(self):
        try:
            self.session.prepare()
            with self._lock:
                self._ready = True
                self._message = ('Ready / Recorded limits and inward margins loaded; no endpoint remeasurement required. '
                                 if self.session.limits_source == 'original_record' else 'Ready / ') + 'Legacy velocity steps / 60 counts per second / stop after measured travel'
            while not self._stop.wait(0.02):
                with self._lock:
                    expired = monotonic() - self._heartbeat > 0.5
                if expired:
                    self.session.fault('ui_timeout')
                self.session.tick()
                try:
                    action, value = self._queue.get_nowait()
                except queue.Empty:
                    action = None
                if action:
                    try:
                        if action == 'step':
                            self.session.step(value, self._stop.is_set)
                        elif action == 'capture':
                            self.session.capture(*value)
                        elif action == 'save':
                            self.session.save()
                        elif action == 'endpoint':
                            self.session.record_endpoint(value)
                        elif action == 'save_limits':
                            self.session.save_limits(value)
                        elif action == 'mark':
                            self.session.mark_endpoint(*value)
                        else:
                            raise ValueError('Unknown commissioning action')
                        with self._lock:
                            self._message = {'mark': 'Limit mark saved / Both endpoints applied' if self.session.limits_saved else 'Limit mark saved / Mark the other endpoint next',
                                             'save': 'Angle mapping saved / Production protection remains unconfirmed',
                                             'save_limits': 'Maximum endpoints and soft limits saved / Continue with angle calibration',
                                             'endpoint': f'Recorded {value} maximum endpoint / No angles required',
                                             'capture': f'Captured pose {value[0] if action == "capture" else ""}',
                                             'step': 'Step sent / Watching selected-motor feedback'}[action]
                    except ValueError as exc:
                        self.session.release()
                        with self._lock:
                            self._message = str(exc)
                with self._lock:
                    if self.session.target is None and self._queue.empty():
                        self._pending = False
                    self._sample = dict(copy.deepcopy(self.session.sample),
                                        phase='Moving' if self.session.target is not None else 'Torque released',
                                        captures=copy.deepcopy(self.session.captures),
                                        endpoints=copy.deepcopy(self.session.endpoints), limits_saved=self.session.limits_saved,
                                        limits_source=self.session.limits_source, bounds=[self.session.low, self.session.high])
        except Exception as exc:
            self._record_failure(exc)
            if self.session.ready and not isinstance(exc, ValueError):
                with self.session.client._bus_lock:
                    self.session.client._latch_load_fault(self.session.mid, 'commissioning_worker_error', monotonic())
                    self.session.client._enforce_load_faults()
            with self._lock:
                self._message = str(exc)
        finally:
            self.session.ready = False
            try:
                self.session.release()
                self._release_confirmed = True
            except Exception as exc:
                self._record_failure(exc)
                with self._lock:
                    self._message = str(exc)
            with self._lock:
                self._ready = False
                if self.session.sample:
                    self._sample = dict(copy.deepcopy(self.session.sample),
                                        phase='Torque released' if self._release_confirmed else 'Release unconfirmed',
                                        captures=copy.deepcopy(self.session.captures),
                                        endpoints=copy.deepcopy(self.session.endpoints), limits_saved=self.session.limits_saved,
                                        limits_source=self.session.limits_source, bounds=[self.session.low, self.session.high])

    def close(self):
        self._stop.set()
        self._thread.join(timeout=3)
        if self._thread.is_alive():
            raise RuntimeError('Commissioning is still stopping; do not start another controller')
        # Retry even after a previous failed release; retain any fault latch.
        self.session.release()
        self._release_confirmed = True
