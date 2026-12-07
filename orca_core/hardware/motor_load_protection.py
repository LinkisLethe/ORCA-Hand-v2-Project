"""Optional host-side load protection; thresholds require physical calibration.

This is not a tension sensor or a real-time hardware safety circuit. All access
to the mixin state is serialized by the motor client's reentrant bus lock.
"""
from collections import deque
from dataclasses import dataclass
import math
import logging
import threading
from ..utils.timing import monotonic

from .motor_client import MotorError


@dataclass(frozen=True)
class LoadProtectionConfig:
    # Physical thresholds are deliberately required, never guessed defaults.
    warning_current_ma: float
    sustained_current_ma: float
    peak_current_ma: float
    rise_rate_ma_s: float
    stall_current_ma: float
    stall_motion_rad: float
    position_error_rad: float
    filter_tau_s: float = 0.05
    sustained_s: float = 0.2
    rise_s: float = 0.15
    stall_s: float = 0.25
    startup_s: float = 0.15
    stale_s: float = 0.5

    def __post_init__(self):
        for name, value in vars(self).items():
            if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value) or value <= 0:
                raise ValueError(f'{name} must be finite and positive')
        if not self.warning_current_ma < self.sustained_current_ma < self.peak_current_ma:
            raise ValueError('Require warning < sustained < peak current')
        if not self.warning_current_ma <= self.stall_current_ma < self.peak_current_ma:
            raise ValueError('Stall current must be between warning and peak')


@dataclass(frozen=True)
class LoadSample:
    timestamp: float
    position_rad: float
    current_ma: float
    filtered_current_ma: float
    rise_rate_ma_s: float
    warning: bool


@dataclass(frozen=True)
class LoadFault:
    reason: str
    timestamp: float
    torque_off_acknowledged: bool = False


class LoadDetector:
    """One motor's detector, with explicit monotonic time for replay/testing."""

    def __init__(self, config):
        self.config = config
        self.sample = None
        self.goal = None
        self.motion_started = None
        self._high_since = None
        self._rise_since = None
        self._positions = deque()

    def set_goal(self, goal, now):
        # Streaming targets must not continually restart the startup grace.
        was_moving = (self.sample is not None and self.goal is not None and
                      abs(self.goal - self.sample.position_rad) > self.config.position_error_rad)
        if not was_moving and (self.sample is None or
                              abs(goal - self.sample.position_rad) > self.config.position_error_rad):
            self.motion_started = now
            self._positions.clear()
            self._rise_since = None
        self.goal = goal

    def update(self, position, current, now):
        c = self.config
        if not all(math.isfinite(v) for v in (position, current, now)):
            return 'invalid_feedback'
        current = abs(current)
        previous = self.sample
        if previous is not None and now <= previous.timestamp:
            return 'invalid_feedback_time'
        if previous is not None and now - previous.timestamp > c.stale_s:
            return 'feedback_timeout'
        dt = now - previous.timestamp if previous else 0
        alpha = -math.expm1(-dt / c.filter_tau_s) if previous else 1
        filtered = previous.filtered_current_ma + alpha * (current - previous.filtered_current_ma) if previous else current
        rate = (filtered - previous.filtered_current_ma) / dt if previous else 0
        self.sample = LoadSample(now, position, current, filtered, rate,
                                 filtered >= c.warning_current_ma)
        # Peak cutoff is independent of startup grace and smoothing.
        if current >= c.peak_current_ma:
            return 'peak_current'
        self._high_since = (now if self._high_since is None else self._high_since) if filtered >= c.sustained_current_ma else None
        if self._high_since is not None and now - self._high_since >= c.sustained_s:
            return 'sustained_current'
        moving = self.goal is not None and abs(self.goal - position) > c.position_error_rad
        after_startup = self.motion_started is not None and now - self.motion_started >= c.startup_s
        rising = moving and after_startup and filtered >= c.warning_current_ma and rate >= c.rise_rate_ma_s
        self._rise_since = (now if self._rise_since is None else self._rise_since) if rising else None
        if self._rise_since is not None and now - self._rise_since >= c.rise_s:
            return 'rising_load'
        if moving and after_startup and filtered >= c.stall_current_ma:
            self._positions.append((now, position))
            # Keep the one sample bracketing the window's beginning.
            while len(self._positions) > 1 and self._positions[1][0] <= now - c.stall_s:
                self._positions.popleft()
            if now - self._positions[0][0] >= c.stall_s:
                positions = [p for _, p in self._positions]
                if max(positions) - min(positions) <= c.stall_motion_rad:
                    return 'stalled_under_load'
        else:
            self._positions.clear()
        return None


class LoadProtectionMixin:
    """Sampling, torque-off latch and command gates shared by real/mock STS."""

    def _init_load_protection(self):
        self._load_detectors = {}
        self._load_faults = {}
        self._load_stop = threading.Event()
        self._load_thread = None
        self._load_started = None
        self._feedback_timestamps = {mid: None for mid in self.motor_ids}

    @property
    def load_protection_configs(self):
        with self._bus_lock:
            return {mid: detector.config for mid, detector in self._load_detectors.items()}

    @property
    def feedback_timestamps(self):
        with self._bus_lock:
            return dict(self._feedback_timestamps)

    @property
    def load_faults(self):
        with self._bus_lock:
            return dict(self._load_faults)

    @property
    def load_samples(self):
        with self._bus_lock:
            return {mid: detector.sample for mid, detector in self._load_detectors.items()}

    def enable_load_protection(self, configs, poll_interval_s=0.02):
        """Start continuous monitoring with calibrated per-motor thresholds.

        Configure while torque is off, before enabling movement. Every motor
        must have a profile. A fault cannot be cleared on this client instance;
        inspect the mechanism, disconnect, and deliberately create a new client.
        """
        if set(configs) != set(self.motor_ids) or not all(isinstance(c, LoadProtectionConfig) for c in configs.values()):
            raise ValueError('Provide LoadProtectionConfig for every configured motor')
        if not math.isfinite(poll_interval_s) or not 0 < poll_interval_s < min(c.stale_s for c in configs.values()):
            raise ValueError('Polling interval must be positive and shorter than feedback timeout')
        with self._bus_lock:
            self.check_connected()
            if self._load_started is not None or self._load_faults:
                raise MotorError('Load protection cannot be replaced or reset on this client')
            if not all(self._load_torque_is_off(mid) for mid in self.motor_ids):
                raise MotorError('Disable every motor torque before configuring load protection')
            self._load_detectors = {mid: LoadDetector(c) for mid, c in configs.items()}
            self._load_started = monotonic()
            self._load_stop.clear()
            # Establish fresh baselines before returning control to the caller.
            self._poll_load_protection()
            self._load_thread = threading.Thread(target=self._load_worker,
                                                  args=(poll_interval_s,), daemon=True,
                                                  name='sts3215-load-protection')
            self._load_thread.start()

    def _load_worker(self, interval):
        while not self._load_stop.wait(interval):
            with self._bus_lock:
                if self._load_stop.is_set():
                    return
                self._poll_load_protection()

    def _poll_load_protection(self):
        try:
            self.read_position_velocity_current()
        except Exception:
            for mid in self._load_detectors:
                self._latch_load_fault(mid, 'feedback_exception', monotonic())
        now = monotonic()
        for mid, detector in self._load_detectors.items():
            stamp = detector.sample.timestamp if detector.sample else self._load_started
            if now - stamp > detector.config.stale_s:
                self._latch_load_fault(mid, 'feedback_timeout', now)
        self._enforce_load_faults()

    def _observe_load(self, mid, position, current, now, hardware_error=0):
        self._feedback_timestamps[mid] = now
        detector = self._load_detectors.get(mid)
        if detector is None or mid in self._load_faults:
            return
        reason = 'hardware_error' if hardware_error else detector.update(position, current, now)
        if reason:
            self._latch_load_fault(mid, reason, now)
            self._enforce_load_faults()

    def _latch_load_fault(self, mid, reason, now):
        if mid not in self._load_faults:
            logging.error('Motor %s load protection latched: %s', mid, reason)
        self._load_faults.setdefault(mid, LoadFault(reason, now))

    def _enforce_load_faults(self):
        for mid, fault in list(self._load_faults.items()):
            if fault.torque_off_acknowledged:
                continue
            try:
                failed = self.set_torque_enabled([mid], False, retries=0)
                confirmed = mid not in failed and self._load_torque_is_off(mid)
            except Exception:
                continue
            if confirmed:
                self._load_faults[mid] = LoadFault(fault.reason, fault.timestamp, True)

    def _check_load_permission(self, motor_ids):
        if self._load_started is not None:
            now = monotonic()
            for mid in motor_ids:
                detector = self._load_detectors[mid]
                sample = detector.sample
                if sample is None or now - sample.timestamp > detector.config.stale_s:
                    self._latch_load_fault(mid, 'feedback_timeout', now)
            self._enforce_load_faults()
        blocked = {mid: self._load_faults[mid].reason for mid in motor_ids if mid in self._load_faults}
        if blocked:
            raise MotorError(f'Motor load protection is latched: {blocked}')

    def _record_load_goals(self, goals):
        now = monotonic()
        for mid, goal in goals.items():
            if mid in self._load_detectors:
                self._load_detectors[mid].set_goal(goal, now)

    def _stop_load_protection(self):
        # Must run before taking the bus lock: the worker may be waiting for it.
        self._load_stop.set()
        thread = self._load_thread
        if thread is not None and thread is not threading.current_thread():
            thread.join()
