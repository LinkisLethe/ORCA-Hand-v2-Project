"""Read-only STS debug sampling and persistent, operator-labelled limit observations."""
from collections import deque
from datetime import datetime, timezone
import json
import math
from pathlib import Path
import statistics
import threading
from .utils.timing import monotonic
import uuid
import copy

from .hardware.sts3215_client import RAD_PER_COUNT
from .utils.record_labels import DIRECTIONS, direction_key


class LimitDebugSession:
    """Debug state, independent of protection. No motion or threshold updates."""

    def __init__(self, settings_path, motor_ids, *, demo=False, context=None):
        self.settings_path = Path(settings_path).resolve()
        self.settings = json.loads(self.settings_path.read_text(encoding='utf-8'))
        if type(self.settings.get('enabled')) is not bool:
            raise ValueError('Debug enabled must be a boolean')
        for key in ('near_limit_fraction', 'history_seconds', 'sample_interval_s',
                    'max_sample_age_s', 'popup_cooldown_s'):
            value = self.settings[key]
            if not isinstance(value, (float, int)) or not math.isfinite(value) or value <= 0:
                raise ValueError(f'{key} must be a finite positive number')
        if self.settings['near_limit_fraction'] >= 0.5:
            raise ValueError('near_limit_fraction must be less than 0.5')
        self.motor_ids = list(motor_ids)
        self.demo = demo
        self.context = context or {}
        self.session_id = uuid.uuid4().hex
        self._lock = threading.RLock()
        self._enabled = self.settings['enabled']
        self._history = {mid: deque(maxlen=1000) for mid in self.motor_ids}
        self._active = {}
        self._last_popup = {}
        self._events = deque(maxlen=100)
        self.error = None
        source = self.settings_path.parent / self.settings['limits_file']
        raw = json.loads(source.read_text(encoding='utf-8'))
        self.endpoints = {int(m['id']): m for m in raw['motors'] if int(m['id']) in self.motor_ids}
        for motor in self.endpoints.values():
            for endpoint in motor['endpoints']:
                endpoint['direction'] = direction_key(endpoint['direction'])
        name = 'demo_records_file' if demo else 'records_file'
        self.records_path = (self.settings_path.parent / self.settings[name]).resolve()
        override_key = 'demo_overrides_file' if demo else 'overrides_file'
        self.overrides_path = (self.settings_path.parent / self.settings[override_key]).resolve()
        self.overrides = json.loads(self.overrides_path.read_text(encoding='utf-8')) if self.overrides_path.exists() else {}
        self.overrides = {mid: {direction_key(direction): reference for direction, reference in directions.items()}
                          for mid, directions in self.overrides.items()}
        for mid, directions in self.overrides.items():
            for direction, reference in directions.items():
                self._apply_reference(int(mid), direction, reference)

    def _apply_reference(self, motor_id, direction, reference):
        entry = self.endpoints.get(motor_id)
        if entry is None:
            return False
        for endpoint in entry['endpoints']:
            if endpoint['direction'] == direction:
                count = reference['position_counts']
                if not math.isfinite(count) or not 0 <= count <= 4095:
                    raise ValueError('Reference position must be within 0..4095 counts')
                endpoint.update(reference)
                points = [e['position_counts'] for e in entry['endpoints']]
                entry['observed_min_counts'], entry['observed_max_counts'] = min(points), max(points)
                return True
        return False

    @staticmethod
    def _write_json_atomic(path, data):
        path.parent.mkdir(parents=True, exist_ok=True)
        temporary = path.with_name(path.name + '.tmp')
        temporary.write_text(json.dumps(data, ensure_ascii=False, indent=2, allow_nan=False) + '\n', encoding='utf-8')
        temporary.replace(path)

    @property
    def enabled(self):
        with self._lock:
            return self._enabled

    def set_enabled(self, enabled):
        if type(enabled) is not bool:
            raise ValueError('enabled must be a boolean')
        with self._lock:
            updated = dict(self.settings, enabled=enabled)
            temporary = self.settings_path.with_name(self.settings_path.name + '.tmp')
            temporary.write_text(json.dumps(updated, ensure_ascii=False, indent=2) + '\n', encoding='utf-8')
            temporary.replace(self.settings_path)
            self.settings = updated
            self._enabled = enabled
            self._events.clear()
            self._active.clear()
            self._last_popup.clear()
            for history in self._history.values():
                history.clear()

    def ingest(self, motor_id, position_rad, velocity_rad_s, current_ma, *,
               now=None, warning=False, fault=None, filtered_current_ma=None):
        now = monotonic() if now is None else now
        if not all(math.isfinite(v) for v in (position_rad, velocity_rad_s, current_ma, now)):
            return
        with self._lock:
            if not self._enabled:
                return
            history = self._history[motor_id]
            if history and now <= history[-1]['monotonic_s']:
                return
            counts = position_rad / RAD_PER_COUNT
            entry = self.endpoints.get(motor_id)
            near = []
            if entry:
                span = abs(entry['observed_max_counts'] - entry['observed_min_counts'])
                margin = span * self.settings['near_limit_fraction']
                for endpoint in entry['endpoints']:
                    # Distance to a recorded point only; no assumption about valid arc.
                    distance = abs((counts - endpoint['position_counts'] + 2048) % 4096 - 2048)
                    if distance <= margin:
                        near.append(endpoint['direction'])
            sample = dict(monotonic_s=now, observed_at=datetime.now(timezone.utc).isoformat(),
                          position_rad=float(position_rad), position_counts=counts,
                          velocity_rad_s=float(velocity_rad_s), current_ma=float(current_ma),
                          filtered_current_ma=filtered_current_ma,
                          near_directions=near, load_warning=bool(warning), fault=fault)
            history.append(sample)
            while history and now - history[0]['monotonic_s'] > self.settings['history_seconds']:
                history.popleft()
            reasons = tuple(near) + (('Current load warning',) if warning else ()) + ((f'Protection locked: {fault}',) if fault else ())
            previous = self._active.get(motor_id, ())
            if reasons != previous:
                self._active[motor_id] = reasons
                if reasons and now - self._last_popup.get(motor_id, -math.inf) >= self.settings['popup_cooldown_s']:
                    self._events.append(dict(motor_id=motor_id, reasons=reasons, sample=dict(sample)))
                    self._last_popup[motor_id] = now
            self.error = None

    def invalidate(self, message):
        with self._lock:
            self.error = str(message)
            self._events.clear()

    def latest(self):
        with self._lock:
            return {mid: dict(h[-1]) for mid, h in self._history.items() if h}

    def pop_event(self):
        with self._lock:
            return self._events.popleft() if self._enabled and self._events else None

    def mark_limit(self, motor_id, direction, note='', *, now=None):
        """Persist a fresh current sample plus pre-mark history, never a GUI snapshot."""
        now = monotonic() if now is None else now
        direction = direction_key(direction)
        if direction not in DIRECTIONS.values():
            raise ValueError('Select a direction')
        with self._lock:
            if not self._enabled:
                raise ValueError('Debug is off; marking is disabled')
            history = self._history.get(motor_id)
            if self.error or not history or not 0 <= now - history[-1]['monotonic_s'] <= self.settings['max_sample_age_s']:
                raise ValueError('No fresh feedback; restore sampling before marking')
            samples = [dict(s) for s in history if now - s['monotonic_s'] <= self.settings['history_seconds']]
            currents = [abs(s['current_ma']) for s in samples]
            elapsed = samples[-1]['monotonic_s'] - samples[0]['monotonic_s']
            record = dict(schema_version=1, record_id=uuid.uuid4().hex,
                          session_id=self.session_id, marked_at=datetime.now(timezone.utc).isoformat(),
                          demo=self.demo, motor_id=motor_id,
                          joint=self.endpoints.get(motor_id, {}).get('joint_description'),
                          direction=direction, note=note.strip(), label='operator_confirmed_limit',
                          sample_age_s=now - samples[-1]['monotonic_s'], sample=samples[-1],
                          context=self.context, position_reference=copy.deepcopy(self.endpoints.get(motor_id)),
                          history=samples, statistics=dict(sample_count=len(samples),
                          window_s=elapsed, mean_abs_current_ma=statistics.mean(currents),
                          median_abs_current_ma=statistics.median(currents),
                          peak_abs_current_ma=max(currents),
                          current_change_ma_s=(currents[-1] - currents[0]) / elapsed if elapsed > 0 else None))
            self.records_path.parent.mkdir(parents=True, exist_ok=True)
            with self.records_path.open('a', encoding='utf-8') as stream:
                stream.write(json.dumps(record, ensure_ascii=False, allow_nan=False) + '\n')
                stream.flush()
            # The immutable log is authoritative; a failed reference write must
            # not hide that the operator's observation was already saved.
            reference = dict(position_counts=round(samples[-1]['position_counts']),
                             single_turn_angle_deg=math.degrees(samples[-1]['position_rad']),
                             record_id=record['record_id'], marked_at=record['marked_at'],
                             current_statistics=record['statistics'],
                             current_at_mark_ma=samples[-1]['current_ma'],
                             source='operator_mark', reference_only=True)
            matches = any(e['direction'] == direction for e in self.endpoints.get(motor_id, {}).get('endpoints', []))
            record['reference_updated'] = False
            if matches and 0 <= reference['position_counts'] <= 4095:
                updated = copy.deepcopy(self.overrides)
                updated.setdefault(str(motor_id), {})[direction] = reference
                try:
                    self._write_json_atomic(self.overrides_path, updated)
                except OSError as exc:
                    record['reference_update_error'] = str(exc)
                else:
                    self.overrides = updated
                    self._apply_reference(motor_id, direction, reference)
                    record['reference_updated'] = True
            else:
                record['reference_update_error'] = 'Direction has no matching endpoint; mark saved without replacing a reference'
            return record


class DebugSampler:
    """Read on a worker; UI and file writes never hold the client's bus lock."""

    def __init__(self, client, session):
        self.client, self.session = client, session
        self.stop_event = threading.Event()
        self.thread = threading.Thread(target=self._run, daemon=True, name='limit-debug-sampler')

    def start(self):
        self.thread.start()

    def close(self):
        self.stop_event.set()
        self.thread.join(timeout=2)

    def sample_once(self):
        if not self.session.enabled:
            return
        try:
            with self.client._bus_lock:
                state = self.client.read_position_velocity_current()
                fresh = self.client.last_read_ok
                loads = self.client.load_samples
                faults = self.client.load_faults
                stamps = self.client.feedback_timestamps
            if not fresh:
                self.session.invalidate('Incomplete feedback; marking paused')
                return
            for mid, pos, vel, cur in zip(self.client.motor_ids, *state):
                load = loads.get(mid)
                fault = faults.get(mid)
                load_is_fresh = load is not None and load.timestamp == stamps[mid]
                self.session.ingest(mid, pos, vel, cur, now=stamps[mid],
                                    warning=load.warning if load_is_fresh else False,
                                    filtered_current_ma=load.filtered_current_ma if load_is_fresh else None,
                                    fault=fault.reason if fault else None)
        except Exception as exc:
            self.session.invalidate(exc)

    def _run(self):
        while not self.stop_event.is_set():
            self.sample_once()
            self.stop_event.wait(self.session.settings['sample_interval_s'])
