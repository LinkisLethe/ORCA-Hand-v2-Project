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
