"""UI adapters for the working legacy serial and motion controller."""
import copy
import json
import logging
import threading
from datetime import datetime, timezone
from pathlib import Path

from .joint_jog import JOINT_LABELS
from .legacy_motion import LegacyBus, ServoAlarm, StepController, VOLTAGE, position_delta
from .manual_limits import ENDPOINT_MARGIN_COUNTS, arc_for, confirm_direction
from .commissioning import read_limit_store, recorded_endpoints, limit_store_path, write_json_atomic
from .motion_speed import load_action_speed, valid_motor_speed


class LegacyLimits:
    MARGIN = ENDPOINT_MARGIN_COUNTS
    # Retained for older callers; feedback overruns now use position_offset.
    ENDPOINT_TOLERANCE = 3

    def __init__(self, hand, settings_path):
        self.endpoints, self.directions, self.pending = {}, {}, set()
        saved = read_limit_store(hand)['motors']
        self.pose_revisions = {}
        for joint, mid in hand.config.joint_to_motor_map.items():
            record = saved.get(str(mid), {})
            if 'pose_calibration_revision' in record:
                self.pose_revisions[mid] = record['pose_calibration_revision']
            if record.get('pending_endpoints'):
                self.pending.add(mid)
            points = record.get('endpoints') or recorded_endpoints(hand, joint, settings_path)
            if not points or set(points) != {'lower', 'upper'}:
                continue
            if mid == 14 and all(p.get('source') == 'original_record' for p in points.values()):
                points = copy.deepcopy(points)
                for point in points.values():
                    point['direction'] = {'Left': 'Up', 'Right': 'Down'}.get(point['direction'], point['direction'])
            self.endpoints[mid] = {p['direction']: p['position_counts'] for p in points.values()}
            arc = arc_for(hand, mid, points)
            if arc.positive:
                self.directions[mid] = arc.positive

    def ready(self, mid):
        if mid in self.pending or mid not in self.directions:
            return False
        arc = self.arc_for(mid, self.directions)
        return arc is not None and 2 * self.MARGIN < arc[1] and (mid != 1 or arc[1] <= 2048)

    def require_ready(self, ids):
        missing = [str(mid) for mid in ids if not self.ready(mid)]
        if missing:
            raise ValueError('Motor ' + ', '.join(missing) + ': direction or limits unconfirmed. Mark both endpoints in Limit calibration first.')

    def arc_for(self, sid, directions):
        positive = directions.get(sid)
        if positive is None:
            return None
        endpoints = self.endpoints[sid]
        negative = next(name for name in endpoints if name != positive)
        start = endpoints[negative]
        return start, (endpoints[positive] - start) % 4096

    @staticmethod
    def position_offset(position, arc):
        """Unwrap feedback along the confirmed arc, including either overrun."""
        start, span = arc
        if type(position) is not int or not 0 <= position < 4096:
            raise ValueError('Encoder position must be an integer in 0..4095')
        if not 0 < span < 4096:
            raise ValueError('Invalid confirmed travel')
        offset = (position - start) % 4096
        if offset > span and 4096 - offset <= offset - span:
            offset -= 4096
        return offset

    @staticmethod
    def clamp_position(position, arc):
        """Clamp targets to the existing margin, never alter raw feedback."""
        start, span = arc
        if span <= 2 * LegacyLimits.MARGIN:
            raise ValueError('Confirmed travel is too short for margins')
        offset = LegacyLimits.position_offset(position, arc)
        return (start + max(LegacyLimits.MARGIN, min(span - LegacyLimits.MARGIN, offset))) % 4096

    @staticmethod
    def distance_to_limit(position, direction, arc):
        _, span = arc
        offset = LegacyLimits.position_offset(position, arc)
        return span - offset if direction > 0 else offset


class ObservedBus(LegacyBus):
    def __init__(self, serial, hand=None, action='read_feedback'):
        super().__init__(serial)
        self.hand, self.action = hand, action
        self.pose_name = None
        self.positions = {}
        self.wrist_unwrapped = self.wrist_min = self.wrist_max = None
        # Keep the last successful reads for this serial connection, across UI actions.
        self.last_feedback = vars(serial).setdefault('_orca_alarm_feedback', {})

    def read_byte(self, sid, address):
        value = super().read_byte(sid, address)
        if address == VOLTAGE:
            self.last_feedback.setdefault(sid, {})['last_valid_voltage_v'] = value / 10
        return value

    def read_position(self, sid):
        position = super().read_position(sid)
        if sid == 1:
            if self.wrist_unwrapped is None:
                self.wrist_unwrapped = self.wrist_min = self.wrist_max = position
            else:
                self.wrist_unwrapped += position_delta(self.positions[sid], position)
                self.wrist_min = min(self.wrist_min, self.wrist_unwrapped)
                self.wrist_max = max(self.wrist_max, self.wrist_unwrapped)
        self.positions[sid] = position
        self.last_feedback.setdefault(sid, {})['last_valid_position_counts'] = position
        return position

    def alarm(self, sid, status, register):
        if self.hand is None:
            return super().alarm(sid, status, register)
        joint = next((joint for joint, mid in self.hand.config.joint_to_motor_map.items() if mid == sid), None)
        error = ServoAlarm(sid, status, JOINT_LABELS.get(joint, joint))
        feedback = self.last_feedback.get(sid, {})
        report = dict(timestamp_utc=datetime.now(timezone.utc).isoformat(), origin='servo_alarm',
                      action=self.action, motor=sid, joint=joint, alarm_code=status,
                      register=register, error=str(error),
                      last_valid_voltage_v=feedback.get('last_valid_voltage_v'),
                      last_valid_position_counts=feedback.get('last_valid_position_counts'))
        if self.pose_name is not None:
            report['pose_name'] = self.pose_name
        try:
            with limit_store_path(self.hand).with_name('commissioning_errors.jsonl').open('a', encoding='utf-8') as stream:
                stream.write(json.dumps(report, ensure_ascii=False) + '\n')
        except OSError:
            logging.exception('Could not save servo alarm')
        return error


class CalibrationLimits(LegacyLimits):
    """Allow supervised marking with the old engine, bounded to a half-turn for wrist."""
    def __init__(self, hand, settings_path, bus):
        super().__init__(hand, settings_path)
        self.bus, self.motion_sign = bus, 1

    def arc_for(self, sid, directions):
        if sid != 1:
            return None
        if self.bus.wrist_unwrapped is None:
            return None
        start = self.bus.wrist_min if self.motion_sign > 0 else self.bus.wrist_max - 2048
        return start % 4096, 2048


def bus_for(hand, action='read_feedback', pose_name=None):
    """Reuse the connected port; never open a second serial connection."""
    bus = ObservedBus(hand.motor_client.port_handler.ser, hand, action)
    bus.pose_name = pose_name
    return bus


def read_feedback(hand, mid, action='read_feedback'):
    with hand.motor_client._bus_lock:
        bus = bus_for(hand, action)
        position = bus.read_position(mid)
        # Current is displayed and recorded only; it does not gate legacy motion.
        try:
            raw = int.from_bytes(bus.read_register(mid, 69, 2), 'little')
            current = (-(raw & 32767) if raw & 32768 else raw) * 6.5
        except ServoAlarm:
            raise
        except RuntimeError:
            current = None
        return position, 0, current


class LegacyJogWorker:
    def __init__(self, hand, settings_path, joints, sign=None, *, calibration=False):
        self.hand, self.settings_path, self.joints = hand, Path(settings_path), list(joints)
        self.ids = [hand.config.joint_to_motor_map[j] for j in joints]
        if not self.ids or any(mid not in range(1, 18) for mid in self.ids):
            raise ValueError('Select a motor in 1-17')
        if calibration and len(self.ids) != 1:
            raise ValueError('Limit calibration moves one motor at a time')
        self.calibration = calibration
        limits = LegacyLimits(hand, settings_path)
        if not calibration:
            limits.require_ready(self.ids)
        self.operation = 'limit' if calibration else 'joint'
        self.bus = bus_for(hand, f'{self.operation}_feedback')
        self.controller = StepController(self.bus, CalibrationLimits(hand, settings_path, self.bus) if calibration else limits)
        self.controller.directions = dict(self.controller.limits.directions)
        self._lock = threading.Lock()
        self._stop = threading.Event()
        self._halt = threading.Event()
        self._command = ('step', sign) if sign is not None else None
        self._hold = None
        self._ready = sign is None
        self._released = False
        self._message = 'Ready / Legacy controller'
        self._rows = {}
        self._thread = threading.Thread(target=self._run, daemon=True, name='orca-legacy-control')
        self._thread.start()

    @property
    def engaged(self):
        return self._thread.is_alive() or not self._released

    def heartbeat(self):
        # Kept only for compatibility with the frontend refresh interface.
        pass

    def snapshot(self):
        with self._lock:
            return self._message, self._ready and self._command is None, copy.deepcopy(self._rows)

    def step(self, sign):
        return self.submit('step', sign)

    def submit(self, action, value):
        with self._lock:
            if not self._ready or self._command is not None or self._stop.is_set():
                return False
            self._command = (action, value)
            self._ready = False
            return True

    def hold(self, sign, speed=180):
        if sign not in (-1, 1):
            raise ValueError('Choose an arrow direction')
        if self.calibration:
            if not valid_motor_speed(speed) or speed > 300:
                raise ValueError('Hold speed must be in 30..300 counts/s')
        else:
            speed = load_action_speed(self.settings_path)
        with self._lock:
            if self._stop.is_set():
                return False
            self._hold = (sign, speed)
            self._ready = False
            return True

    def halt(self):
        with self._lock:
            self._command = self._hold = None
            self._halt.set()
            self._ready = False

    def _start(self, sign, **kwargs):
        if not self.calibration:
            limits = LegacyLimits(self.hand, self.settings_path)
            limits.require_ready(self.ids)
            self.controller.limits = limits
            self.controller.directions = dict(limits.directions)
        self.controller.limits.motion_sign = sign
        self.controller.start(self.ids, sign, **kwargs)

    def _run(self):
        serial = self.bus.serial
        old_timeouts = (serial.timeout, getattr(serial, 'write_timeout', None))
        try:
            self.hand.motor_client._stop_load_protection()
            with self.hand.motor_client._bus_lock:
                serial.timeout, serial.write_timeout = 0.005, 0.2
            while not self._stop.wait(0.005):
                with self._lock:
                    command, self._command = self._command, None
                    hold, self._hold = self._hold, None
                with self.hand.motor_client._bus_lock:
                    if self._halt.is_set():
                        self.controller.halt()
                        self.bus.action = f'{self.operation}_feedback'
                        self._halt.clear()
                        command = hold = None
                    if self._stop.is_set():
                        break
                    if command:
                        action, value = command
                        self.bus.action = f'{self.operation}_{action}'
                        if action == 'step':
                            self._start(value)
                        elif action == 'mark':
                            self.controller.halt()
                            self._mark(value)
                        else:
                            raise ValueError('Unknown legacy action')
                    if hold and not self._stop.is_set() and not self._halt.is_set():
                        self.controller.halt()
                        self.bus.action = f'{self.operation}_hold'
                        self._start(hold[0], continuous=True, speed=hold[1])
                    if self._stop.is_set() or self._halt.is_set():
                        self.controller.halt()
                    moving = self.controller.poll()
                    rows = {}
                    for joint, mid in zip(self.joints, self.ids):
                        position = self.bus.positions.get(mid)
                        if position is None:
                            position = self.bus.read_position(mid)
                        rows[joint] = dict(position_counts=position, current_ma=None,
                                           limit_direction=self.controller.direction if mid in self.controller.limited else None,
                                           speed_counts_s=self.controller.speed * self.controller.direction if mid in self.controller.active else 0,
                                           target=(position + self.controller.direction * 11) % 4096 if mid in self.controller.active else None)
                with self._lock:
                    self._rows = rows
                    self._ready = not moving
                    if not moving:
                        self.bus.action = f'{self.operation}_feedback'
                    if command and command[0] == 'mark':
                        self._message = 'Limit mark saved / Legacy controller'
                    elif moving:
                        self._message = 'Holding / Release the arrow to stop' if self.controller.continuous else 'Moving one small step / Legacy controller'
                    elif self._message != 'Limit mark saved / Legacy controller':
                        self._message = 'Stopped / Legacy controller' + (' / Recorded limit reached' if self.controller.limited else '')
            self._message = 'Stopped / Selected joint torque released'
        except Exception as exc:
            self._message = str(exc)
            logging.exception('Legacy control failed for motors %s', self.ids)
            if not isinstance(exc, ServoAlarm):
                try:
                    with limit_store_path(self.hand).with_name('commissioning_errors.jsonl').open('a', encoding='utf-8') as stream:
                        stream.write(json.dumps(dict(timestamp_utc=datetime.now(timezone.utc).isoformat(),
                            origin='legacy_controller', selected_motors=self.ids, error=str(exc),
                            positions_counts=dict(self.bus.positions),
                            motion_fault=self.controller.last_fault)) + '\n')
                except OSError:
                    logging.exception('Could not save legacy failure')
        finally:
            try:
                with self.hand.motor_client._bus_lock:
                    try:
                        self.bus.action = 'release_torque'
                        self.controller.stop()
                    finally:
                        serial.timeout, serial.write_timeout = old_timeouts
                self._released = True
            except Exception as exc:
                self._message = f'Stop failed: {exc}'
            self._ready = False

    def _mark(self, value):
        side, description, direction, note, _ = value
        mid, joint = self.ids[0], self.joints[0]
        position, _, current = read_feedback(self.hand, mid, 'limit_mark')
        if not description.strip() or not direction.strip() or direction.strip() in ('Count +', 'Count -', 'Move', 'Unlabelled'):
            raise ValueError('Enter a joint name and movement direction')
        direction = direction.strip()
        previous = LegacyLimits(self.hand, self.settings_path)
        positive = previous.directions.get(mid)
        mark_changed = (previous.endpoints.get(mid, {}).get(direction) != position or positive is None
                        or (positive == direction) != (side == 'upper'))
        sample = dict(position_counts=position, current_ma=current, speed_counts_s=0,
                      timestamp_utc=datetime.now(timezone.utc).isoformat(), joint_description=description.strip(),
                      direction=direction.strip(), source='operator_mark', note=note)
        store = read_limit_store(self.hand)
        entry = store['motors'].setdefault(str(mid), dict(joint=joint))
        points = copy.deepcopy(entry.get('pending_endpoints') or {})
        points[side] = sample
        entry['pending_endpoints'] = points
        invalid = None
        if set(points) == {'lower', 'upper'}:
            span = (points['upper']['position_counts'] - points['lower']['position_counts']) % 4096
            if points['lower']['direction'] == points['upper']['direction']:
                invalid = 'Both endpoints have the same direction label. Correct the label at one endpoint and mark it again.'
            elif mid == 1 and span > 2048:
                invalid = 'Wrist limits exceed 180 degrees. Marks retained; correct the endpoints before Joint control.'
            elif span <= 2 * ENDPOINT_MARGIN_COUNTS:
                invalid = f'Endpoints are too close for the {ENDPOINT_MARGIN_COUNTS}-count margins. Marks retained; recheck both endpoints.'
            else:
                geometry = {point['direction']: point['position_counts'] for point in points.values()}
                changed = (previous.endpoints.get(mid) != geometry
                           or previous.directions.get(mid) != points['upper']['direction'])
                entry.update(endpoints=points, observed_counts=[points['lower']['position_counts'], points['upper']['position_counts']],
                             margin_counts=ENDPOINT_MARGIN_COUNTS, coordinates_confirmed=True)
                if changed:
                    entry['pose_calibration_revision'] = sample['timestamp_utc']
                entry.pop('pending_endpoints', None)
                if changed:
                    confirm_direction(self.hand, mid, points, points['upper']['direction'])
        write_json_atomic(limit_store_path(self.hand), store)
        if mark_changed and self.settings_path.exists():
            settings = json.loads(self.settings_path.read_text(encoding='utf-8'))
            if settings['hardware'].get('confirmed'):
                settings['hardware']['confirmed'] = False
                write_json_atomic(self.settings_path, settings)
        history = limit_store_path(self.hand).with_name('commissioning_samples.jsonl')
        with history.open('a', encoding='utf-8') as stream:
            stream.write(json.dumps(dict(kind='limit_mark', motor=mid, joint=joint, endpoint=side, sample=sample)) + '\n')
        record_path = limit_store_path(self.hand).with_name('servo_records.txt')
        with record_path.open('a', encoding='utf-8') as stream:
            stream.write(f"{sample['timestamp_utc']} | ID={mid} | position_counts={position} | single_turn_angle_deg={position * 360 / 4096:.3f} | joint={description} | note={direction}\n")
        if invalid:
            raise ValueError(invalid)
        self.controller.limits = CalibrationLimits(self.hand, self.settings_path, self.bus) if self.calibration else LegacyLimits(self.hand, self.settings_path)
        self.controller.directions = dict(self.controller.limits.directions)

    def stop(self):
        self._stop.set()
        if not self._thread.is_alive() and not self._released:
            with self.hand.motor_client._bus_lock:
                self.bus.action = 'release_torque'
                self.controller.stop()
            self._released = True
            self._message = 'Stopped / Selected joint torque released'

    def close(self):
        self.stop()
        self._thread.join(5)
        if self._thread.is_alive():
            raise RuntimeError('Still stopping the legacy controller')
        if not self._released:
            raise RuntimeError(self._message)


class LegacyMarkSession:
    def __init__(self, hand, joint, bounds, caps, allow_mode_change, settings_path):
        self.hand, self.joint, self.settings_path = hand, joint, settings_path
        self.endpoint_editing = True


class LegacyMarkWorker(LegacyJogWorker):
    def __init__(self, session):
        self.session = session
        super().__init__(session.hand, session.settings_path, [session.joint], calibration=True)

    @property
    def finished_safely(self):
        return not self.engaged

    def snapshot(self):
        message, ready, rows = super().snapshot()
        sample = rows.get(self.joints[0])
        if sample:
            entry = read_limit_store(self.hand)['motors'].get(str(self.ids[0]), {})
            sample['limits_saved'] = bool(entry.get('observed_counts')) and not entry.get('pending_endpoints')
        return message, ready, sample
