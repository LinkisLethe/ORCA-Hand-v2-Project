"""In-memory STS3215 position client; no physical dynamics are simulated."""
import threading
from ..utils.timing import monotonic

from .mock_feetech_client import MockFeetechClient
from .sts3215_client import RAD_PER_COUNT, STS3215Semantics
from .motor_client import MotorError


class MockSTS3215Client(STS3215Semantics, MockFeetechClient):
    def __init__(self, *args, **kwargs):
        super().__init__(*args, **kwargs)
        self._bus_lock = threading.RLock()
        self._position_limits_counts = {mid: (0, 4095) for mid in self.motor_ids}
        self._torque_limits = {mid: 1000 for mid in self.motor_ids}
        self._manual_velocity = {}
        self._manual_last_read = {}
        self._manual_sample_period = None
        self._init_load_protection()

    def connect(self):
        if self._load_started is not None:
            raise MotorError('Create a new client after disconnecting load protection')
        super().connect()

    def disconnect(self):
        if hasattr(self, '_load_stop'):
            self._stop_load_protection()
        super().disconnect()

    def _load_torque_is_off(self, mid):
        return not self._torque_enabled[mid]

    def set_torque_enabled(self, motor_ids, enabled, retries=3, retry_interval=0.25):
        with self._bus_lock:
            ids = self._validate_ids(motor_ids)
            if enabled:
                self._check_load_permission(ids)
            return super().set_torque_enabled(ids, enabled, retries, retry_interval)

    def read_position_velocity_current(self):
        with self._bus_lock:
            state = super().read_position_velocity_current()
            for mid, position, current in zip(self.motor_ids, state.position, state.current):
                self._observe_load(mid, position, current, monotonic())
            return state

    def set_operating_mode(self, motor_ids, mode):
        self._validate_mode(mode)
        self._validate_ids(motor_ids)
        self.check_connected()

    def read_commissioning_feedback(self, motor_id):
        self._validate_ids([motor_id])
        self.check_connected()
        if motor_id in self._manual_velocity:
            now = monotonic()
            elapsed = (now - self._manual_last_read.get(motor_id, now)
                       if self._manual_sample_period is None else self._manual_sample_period)
            self._manual_last_read[motor_id] = now
            speed = self._manual_velocity[motor_id] if self._torque_enabled[motor_id] else 0
            self._pos[motor_id] += speed * elapsed * RAD_PER_COUNT
            self._vel[motor_id] = speed * RAD_PER_COUNT
        return self._pos[motor_id] / RAD_PER_COUNT, self._vel[motor_id] / RAD_PER_COUNT, self._cur[motor_id]

    def prepare_manual_velocity(self, motor_id, allow_change=False):
        self._validate_ids([motor_id])
        self.set_torque_enabled([motor_id], False)
        if self._operating_mode[motor_id] != 1 and not allow_change:
            raise MotorError('Allow velocity-mode setup before starting manual control')
        self._operating_mode[motor_id] = 1
        self.write_manual_velocity(motor_id, 0)
        self.set_torque_enabled([motor_id], False)

    def write_manual_velocity(self, motor_id, speed):
        self._validate_ids([motor_id])
        if type(speed) is not int or not -300 <= speed <= 300:
            raise ValueError('Invalid manual velocity')
        if speed:
            self._check_load_permission([motor_id])
        self._manual_velocity[motor_id] = speed
        # Model the observed hardware side effect, including zero-speed writes.
        self._torque_enabled[motor_id] = True
        self._manual_last_read[motor_id] = monotonic()
        self._vel[motor_id] = speed * RAD_PER_COUNT

    def verify_manual_velocity(self, motor_id, speed):
        if self._operating_mode[motor_id] != 1 or self._manual_velocity.get(motor_id) != speed:
            raise MotorError('Manual velocity readback failed')

    def prepare_commissioning_mode(self, motor_id, allow_change=False, bounds=None):
        self._validate_ids([motor_id])
        self.set_torque_enabled([motor_id], False)
        if self._operating_mode[motor_id] != 0 and not allow_change:
            raise MotorError('Select Allow position-mode setup, then start again')
        self._operating_mode[motor_id] = 0

    def verify_commissioning_settings(self, motor_id, position, torque, speed):
        if (round(self._pos[motor_id] / RAD_PER_COUNT) != position or
                self._torque_limits[motor_id] != torque or self._profile_velocity[motor_id] != speed):
            raise MotorError('Commissioning setting readback failed')

    def write_desired_pos(self, motor_ids, positions):
        self.check_connected()
        with self._bus_lock:
            plan = self._position_plan(motor_ids, positions)
            self._check_load_permission(plan)
            self._record_load_goals({mid: v * RAD_PER_COUNT for mid, v in plan.items()})
            for mid, value in plan.items():
                self._pos[mid] = value * RAD_PER_COUNT

    def write_profile_velocity(self, motor_ids, profile_velocity):
        plan = self._values(motor_ids, profile_velocity, 0, 32766, integer=True)
        self.check_connected()
        with self._bus_lock:
            self._check_load_permission(plan)
            self._profile_velocity.update(plan)

    def write_torque_limit(self, motor_ids, limits):
        plan = self._values(motor_ids, limits, 0, 1000, integer=True)
        self.check_connected()
        with self._bus_lock:
            self._check_load_permission(plan)
            self._torque_limits.update(plan)
