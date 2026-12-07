"""Bounded manual motor steps and operator-labelled endpoint records."""
import copy
import threading

from .commissioning import CommissioningCaps, CommissioningSession, initial_trial_bounds, read_limit_store, recorded_endpoints, record_failure
from .joint_jog import JOINT_LABELS
from .utils.timing import monotonic
from .utils.record_labels import direction_label
from .manual_limits import arc_for


def motor_records(hand, settings_path):
    """Return named directions in decreasing/increasing encoder order."""
    saved = read_limit_store(hand)['motors']
    rows = []
    for joint, mid in sorted(hand.config.joint_to_motor_map.items(), key=lambda item: item[1]):
        stored = saved.get(str(mid), {})
        endpoints = stored.get('endpoints') or recorded_endpoints(hand, joint, settings_path) or {}
        if mid == 14 and endpoints and all(p.get('source') == 'original_record' for p in endpoints.values()):
            endpoints = copy.deepcopy(endpoints)
            for point in endpoints.values():
                point['direction'] = {'Left': 'Up', 'Right': 'Down'}.get(point['direction'], point['direction'])
        pending = stored.get('pending_endpoints', {})
        # A new calibration requires two fresh marks; do not disguise an old
        # reference as the missing half of the current calibration.
        display = pending or endpoints
        lower, upper = display.get('lower', {}), display.get('upper', {})
        label = next((point['joint_description'] for point in display.values()
                      if point.get('source') == 'operator_mark' and point.get('joint_description')), JOINT_LABELS[joint])
        arc = arc_for(hand, mid, endpoints) if mid != 1 and endpoints and all(p.get('source') == 'original_record' for p in endpoints.values()) and not stored.get('observed_counts') and not stored.get('pending_endpoints') else None
        left = direction_label(lower.get('direction', 'Unlabelled'))
        right = direction_label(upper.get('direction', 'Unlabelled'))
        if arc:
            positive = arc.positive
            right = positive or 'Count +'
            left = next((name for name, _ in arc.endpoints if name != positive), '') if positive else 'Count -'
            if positive:
                upper = next(point for point in endpoints.values() if point['direction'] == positive)
                lower = next(point for point in endpoints.values() if point['direction'] != positive)
        rows.append(dict(motor=mid, joint=joint, label=label, endpoints=endpoints,
                         left=left, right=right,
                         direction_confirmed=bool(endpoints) and not stored.get('pending_endpoints') and (arc is None or arc.positive is not None),
                         lower=lower.get('position_counts'), upper=upper.get('position_counts'),
                         saved=bool(stored.get('observed_counts')), pending=bool(pending),
                         pending_sides=tuple(pending)))
    return rows


class RawJogWorker:
    """One serial owner for all selected motors, without joint-angle prerequisites."""
    def __init__(self, hand, settings_path, joints, sign):
        if not joints or len(set(joints)) != len(joints):
            raise ValueError('Select one or more joints')
        self.sessions = []
        for joint in joints:
            bounds = initial_trial_bounds(hand, joint, settings_path)
            session = CommissioningSession(hand, joint, bounds, CommissioningCaps(), True, settings_path)
            if not session.limits_saved:
                raise ValueError(f'Motor {session.mid}: record both endpoints in Limit calibration first')
            self.sessions.append(session)
        if len(self.sessions) > 1 and any(s.manual_arc and s.manual_arc.positive is None for s in self.sessions):
            raise ValueError('Confirm each right-arrow direction first. Select one joint for a direction probe.')
        self._lock = threading.Lock()
        self._stop = threading.Event()
        self._heartbeat = monotonic()
        self._command = sign
        self._direction = sign
        self._hold = None
        self._hold_started = False
        self._ready = False
        self._message = 'Preparing selected motors...'
        self._rows = {}
        self._released = False
        self._thread = threading.Thread(target=self._run, daemon=True, name='orca-manual-steps')
        self._thread.start()

    @property
    def engaged(self):
        return self._thread.is_alive() or not self._released

    def heartbeat(self):
        with self._lock:
            self._heartbeat = monotonic()

    def snapshot(self):
        with self._lock:
            return self._message, self._ready and self._command is None, copy.deepcopy(self._rows)

    def step(self, sign):
        with self._lock:
            if not self._ready or self._command is not None or self._stop.is_set() or self._hold is not None:
                return False
            if sign not in (-1, 1):
                raise ValueError('Direction must be left or right')
            self._command, self._ready = sign, False
            self._direction = sign
            return True

    def hold(self, sign, speed=180):
        with self._lock:
            if self._stop.is_set() or sign != self._direction:
                return False
            if type(speed) is not int or not 30 <= speed <= 300:
                raise ValueError('Hold speed must be an integer in 30..300 counts/s')
            self._hold = (sign, speed)
            return True

    def _run(self):
        current_session = None
        try:
            for index, session in enumerate(self.sessions):
                current_session = session
                if self._stop.is_set():
                    return
                session.prepare(release_all=index == 0)
            while not self._stop.wait(0.02):
                with self._lock:
                    expired = monotonic() - self._heartbeat > 0.5
                    sign = self._command
                    self._command = None
                    hold = self._hold
                if expired:
                    current_session = self.sessions[0]
                    current_session.fault('ui_timeout')
                if sign is not None:
                    # Check every selected target before sending the first goal.
                    for session in self.sessions:
                        current_session = session
                        count = session.read()
                        target = round(count) + sign * session.caps.step_counts
                        if not session.position_allowed(count) or not session.allowed_move(count, target):
                            raise ValueError(f'Motor {session.mid}: limit reached; no group step sent')
                    for session in self.sessions:
                        current_session = session
                        session.step(sign, self._stop.is_set)
                if hold is not None and not self._hold_started and not self._stop.is_set():
                    direction, speed = hold
                    for session in self.sessions:
                        current_session = session
                        if session.target is None:
                            count = session.read()
                            if not session.allowed_move(count, count + direction * session.caps.step_counts):
                                raise ValueError(f'Motor {session.mid}: limit reached; no continuous movement sent')
                    for session in self.sessions:
                        current_session = session
                        session.start_hold(direction, speed, self._stop.is_set)
                    self._hold_started = True
                rows = {}
                for session in self.sessions:
                    current_session = session
                    session.tick(self._stop.is_set)
                    rows[session.joint] = dict(session.sample, target=session.target)
                with self._lock:
                    self._rows = rows
                    self._ready = all(session.target is None for session in self.sessions)
                    unknown = any(s.manual_arc and s.manual_arc.positive is None for s in self.sessions)
                    self._message = ('Limit reached / Release the arrow before moving again'
                                     if self._hold_started and self._ready else
                                     'Holding / Release the arrow to stop' if self._hold_started else
                                     'Direction probe complete / Confirm the observed right-arrow movement'
                                     if self._ready and unknown else
                                     'Step complete / Select joints and use the arrows' if self._ready else 'Moving selected joints...')
            with self._lock:
                self._message = 'Stopped / Selected joint torque released'
        except Exception as exc:
            if current_session is not None:
                if not isinstance(exc, ValueError) and current_session.mid not in current_session.client.load_faults:
                    with current_session.client._bus_lock:
                        current_session.client._latch_load_fault(current_session.mid, f'manual_worker_error: {exc}', monotonic())
                record_failure(current_session, exc)
            with self._lock:
                self._message = (f'Motor {current_session.mid}: {exc}'
                                 if current_session is not None and not str(exc).startswith('Motor ')
                                 else str(exc))
        finally:
            released = True
            for session in self.sessions:
                try:
                    session.release()
                except Exception as exc:
                    released = False
                    record_failure(session, exc)
                    with self._lock:
                        self._message = str(exc)
            with self._lock:
                self._ready, self._released = False, released

    def stop(self):
        self._stop.set()

    def close(self):
        self.stop()
        self._thread.join(3)
        if self._thread.is_alive():
            raise RuntimeError('Still stopping; wait before starting another controller')
        if not self._released:
            for session in self.sessions:
                session.release()
            self._released = True
