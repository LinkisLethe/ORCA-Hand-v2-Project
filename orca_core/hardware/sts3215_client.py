"""STS3215 single-turn position driver using the bundled SCServo transport.

The public position frame is positive raw counts * 2*pi/4096, without the
HLS driver's sign inversion. Register 44 is NOT a goal-current register.
No EEPROM calibration or current-based motion is implemented here.
"""
import atexit
import logging
import math
import threading
import time
from ..utils.timing import monotonic

import numpy as np

from ..constants import POSITION, STS3215
from .feetech import COMM_SUCCESS, GroupSyncWrite, PortHandler
from .feetech.sms_sts import sms_sts
from .motor_client import MotorClient, MotorError, MotorRead, MotionTimeoutError
from .motor_load_protection import LoadProtectionMixin

RAD_PER_COUNT = 2 * math.pi / 4096
MODEL_NUMBER = 777  # model bytes 9, 3, little-endian


class STS3215Semantics(LoadProtectionMixin):
    """Shared real/mock capabilities and validation; no bus operations."""

    motor_type = STS3215
    factory_default_id = 1
    factory_default_baudrate = 1_000_000
    baud_rate_map = {1_000_000: 0, 500_000: 1, 250_000: 2, 128_000: 3,
                     115_200: 4, 57_600: 6, 38_400: 7}
    requires_unpowered_hotplug = True
    waits_for_motion = True
    supports_multi_turn = False
    supported_modes = frozenset({POSITION})
    position_range_rad = (0.0, 4095 * RAD_PER_COUNT)
    current_scale_ma = 6.5  # feedback only
    max_current_ma = 0
    default_max_current_ma = 0
    default_calibration_current_ma = 0
    hardware_error_bits = ((1, 'input_voltage'), (2, 'angle_sensor'),
                           (4, 'overheating'), (8, 'overcurrent'),
                           (16, 'angle'), (32, 'overload'))

    @property
    def requires_offset_calibration(self):
        return False

    def calibrate_offset(self, motor_id, upper=True):
        raise NotImplementedError('STS3215 offset calibration requires hardware validation')

    def _validate_ids(self, motor_ids):
        ids = list(motor_ids)
        if len(set(ids)) != len(ids) or any(mid not in self.motor_ids for mid in ids):
            raise ValueError('Motor IDs must be unique and configured on this client')
        return ids

    def _values(self, motor_ids, values, low, high, *, integer=False):
        ids = self._validate_ids(motor_ids)
        if len(ids) != len(values):
            raise ValueError('motor_ids and values must have the same length')
        values = [float(value) for value in values]
        if any(not math.isfinite(v) or not low <= v <= high or
               (integer and v != int(v)) for v in values):
            raise ValueError(f'Values must be finite and within [{low}, {high}]')
        return dict(zip(ids, values))

    def set_position_limits_counts(self, limits):
        """Set all motors' soft limits, in an explicitly confirmed non-wrapping frame.

        Supply integer {id: (low, high)} after subtracting mechanical margins.
        This does not change EEPROM or infer limits from measured endpoints.
        """
        if set(limits) != set(self.motor_ids):
            raise ValueError('Provide position limits for every configured motor')
        plan = {}
        for mid, pair in limits.items():
            if len(pair) != 2:
                raise ValueError('Each position limit must contain two counts')
            low, high = pair
            if any(not math.isfinite(v) or v != int(v) for v in pair) or not 0 <= low < high <= 4095:
                raise ValueError('Limits must be integers with 0 <= low < high <= 4095')
            plan[mid] = (int(low), int(high))
        with self._bus_lock:
            self._position_limits_counts = plan

    def _position_plan(self, motor_ids, positions):
        values = self._values(motor_ids, positions, -math.inf, math.inf)
        return {mid: min(high, max(low, round(value / RAD_PER_COUNT)))
                for mid, value in values.items()
                for low, high in [self._position_limits_counts[mid]]}

    def _current_ceiling_ma(self, motor_id):
        return None

    def read_current_limits(self):
        return {mid: None for mid in self.motor_ids}

    def write_desired_current(self, motor_ids, currents):
        # MotorClient contract: validate but skip motors with no goal current.
        self._values(motor_ids, currents, 0, math.inf)
        self.check_connected()
        if any(float(value) > 0 for value in currents):
            logging.warning('STS3215 has no goal-current control; current request ignored. '
                            'Use write_torque_limit with raw 0..1000 units instead.')

    @staticmethod
    def _validate_mode(mode):
        if mode != 3:
            raise ValueError('STS3215 supports only position mode (3); '
                             'current-based calibration/tensioning is unavailable')


class STS3215Client(STS3215Semantics, MotorClient):
    """Position-only driver. All bus operations are serialized with an RLock."""

    def __init__(self, motor_ids, port='/dev/ttyUSB0', baudrate=1_000_000,
                 lazy_connect=False):
        self.motor_ids = list(motor_ids)
        if (not self.motor_ids or len(set(self.motor_ids)) != len(self.motor_ids)
                or any(type(mid) is not int or not 0 <= mid <= 253 for mid in self.motor_ids)):
            raise ValueError('Supply unique integer motor IDs in 0..253')
        self.port_name, self.baudrate = port, baudrate
        self.lazy_connect = lazy_connect
        self.port_handler = PortHandler(port)
        self.packet_handler = sms_sts(self.port_handler)
        self._bus_lock = threading.RLock()
        self._connected = False
        self._last_read_ok = False
        self._position_limits_counts = {mid: (0, 4095) for mid in self.motor_ids}
        self._cache = np.zeros((3, len(self.motor_ids)))
        self._init_load_protection()

    @property
    def is_connected(self):
        return self._connected and self.port_handler.is_open

    @property
    def last_read_ok(self):
        """Whether the latest complete STS feedback is fresh and fault-free."""
        return self._last_read_ok

    def check_connected(self):
        if self.lazy_connect and not self.is_connected:
            self.connect()
        if not self.is_connected:
            raise OSError('Must call connect() first')

    def connect(self):
        with self._bus_lock:
            if self._connected:
                raise RuntimeError('Client is already connected')
            if self._load_started is not None:
                raise MotorError('Create a new client after disconnecting load protection')
            try:
                self.port_handler.baudrate = self.baudrate
                if not self.port_handler.openPort():
                    raise OSError(f'Cannot open {self.port_name}')
                # Read-only validation: never energize or change EEPROM here.
                for mid in self.motor_ids:
                    model, result, _ = self.packet_handler.ping(mid)
                    if result != COMM_SUCCESS or model != MODEL_NUMBER:
                        raise MotorError(f'Motor {mid} did not identify as STS3215 (model={model})')
                self._connected = True
                self.OPEN_CLIENTS.add(self)
            except Exception:
                if self.port_handler.is_open:
                    self.port_handler.closePort()
                raise

    @staticmethod
    def probe(port, baudrate, motor_ids):
        client = STS3215Client(motor_ids, port, baudrate)
        try:
            client.connect()
            return True
        except (OSError, MotorError):
            return False
        finally:
            # Probe is read-only, including teardown (no torque-disable writes).
            if client.port_handler.is_open:
                client.port_handler.closePort()
            client._connected = False
            client.OPEN_CLIENTS.discard(client)

    def disconnect(self):
        self._stop_load_protection()
        with self._bus_lock:
            if not self._connected:
                return
            try:
                self.set_torque_enabled(self.motor_ids, False, retries=0)
            finally:
                self.port_handler.closePort()
                self._connected = False
                self._last_read_ok = False
                self.OPEN_CLIENTS.discard(self)

    def set_torque_enabled(self, motor_ids, enabled, retries=3, retry_interval=0.25):
        ids = self._validate_ids(motor_ids)
        self.check_connected()
        with self._bus_lock:
            if enabled:
                self._check_load_permission(ids)
            pending, attempts = ids, 0
            while pending:
                failed = []
                for mid in pending:
                    result, error = self.packet_handler.write1ByteTxRx(mid, 40, int(bool(enabled)))
                    if result != COMM_SUCCESS or error:
                        self._flush_input_buffer()
                        failed.append(mid)
                pending = failed
                if not pending or (retries >= 0 and attempts >= retries):
                    break
                attempts += 1
                time.sleep(retry_interval)
            if pending:
                logging.error('STS3215 torque write failed for %s', pending)
            return pending

    def set_operating_mode(self, motor_ids, mode):
        self._validate_mode(mode)
        ids = self._validate_ids(motor_ids)
        self.check_connected()
        with self._bus_lock:
            # Do not rewrite EEPROM without hardware validation. A device in
            # another mode must first be configured using the vendor utility.
            for mid in ids:
                value, result, error = self.packet_handler.read1ByteTxRx(mid, 33)
                if result != COMM_SUCCESS or error or value != 0:
                    self._flush_input_buffer()
                    raise MotorError(f'Motor {mid} must already be in STS position mode 0')

    def _sync_write(self, address, length, plan):
        self.check_connected()
        if not plan:
            return
        with self._bus_lock:
            writer = GroupSyncWrite(self.packet_handler, address, length)
            try:
                for mid, data in plan.items():
                    if not writer.addParam(mid, data):
                        raise MotorError(f'Cannot queue motor {mid}')
                if writer.txPacket() != COMM_SUCCESS:
                    self._flush_input_buffer()
                    raise MotorError(f'STS3215 sync write failed at register {address}')
            finally:
                writer.clearParam()

    @staticmethod
    def _word(value):
        return [int(value) & 255, (int(value) >> 8) & 255]

    def write_desired_pos(self, motor_ids, positions):
        with self._bus_lock:
            plan = self._position_plan(motor_ids, positions)
            self._check_load_permission(plan)
            self._sync_write(42, 2, {mid: self._word(v) for mid, v in plan.items()})
            self._record_load_goals({mid: v * RAD_PER_COUNT for mid, v in plan.items()})

    def write_profile_velocity(self, motor_ids, profile_velocity):
        """Set unsigned position-profile speed in counts/second, 0 = unrestricted."""
        plan = self._values(motor_ids, profile_velocity, 0, 32766, integer=True)
        # Clear the time field as in the bundled STS SDK; never put current here.
        with self._bus_lock:
            self._check_load_permission(plan)
            self._sync_write(44, 4, {mid: [0, 0] + self._word(v) for mid, v in plan.items()})

    def write_torque_limit(self, motor_ids, limits):
        """Set SRAM torque cap in raw 0..1000 units (1000 = 100%), not mA."""
        plan = self._values(motor_ids, limits, 0, 1000, integer=True)
        with self._bus_lock:
            self._check_load_permission(plan)
            self._sync_write(48, 2, {mid: self._word(v) for mid, v in plan.items()})

    def read_position_velocity_current(self):
        self.check_connected()
        with self._bus_lock:
            self._last_read_ok = True
            for index, mid in enumerate(self.motor_ids):
                data, result, error = self.packet_handler.readTxRx(mid, 56, 15)
                if result != COMM_SUCCESS or len(data) != 15:
                    self._flush_input_buffer()
                    self._last_read_ok = False
                    continue
                if error:
                    # Preserve diagnostic values, but do not qualify a hardware
                    # fault as usable feedback for arming or manual marking.
                    self._last_read_ok = False
                    logging.warning('STS3215 motor %s status: %s', mid, self.decode_hardware_error(error))
                values = [data[offset] | data[offset + 1] << 8 for offset in (0, 2, 13)]
                position, speed, current = [self.packet_handler.scs_tohost(v, 15) for v in values]
                self._cache[:, index] = (position * RAD_PER_COUNT,
                                         speed * RAD_PER_COUNT, current * 6.5)
                self._observe_load(mid, position * RAD_PER_COUNT, current * 6.5,
                                   monotonic(), error)
            return MotorRead(*(row.copy() for row in self._cache))

    def _load_torque_is_off(self, mid):
        value, result, error = self.packet_handler.read1ByteTxRx(mid, 40)
        return result == COMM_SUCCESS and error == 0 and value == 0

    def _read_byte(self, mid, address):
        value, result, error = self.packet_handler.read1ByteTxRx(mid, address)
        if result != COMM_SUCCESS or error:
            self._flush_input_buffer()
            return None
        return value

    def read_temperature(self):
        self.check_connected()
        with self._bus_lock:
            return np.array([float(v) if v is not None else np.nan
                             for mid in self.motor_ids
                             for v in [self._read_byte(mid, 63)]])

    def read_hardware_error(self, motor_id):
        self._validate_ids([motor_id])
        self.check_connected()
        with self._bus_lock:
            return self._read_byte(motor_id, 65)

    def read_status_is_done_moving(self):
        self.check_connected()
        with self._bus_lock:
            return all(self._read_byte(mid, 66) == 0 for mid in self.motor_ids)

    def wait_for_motion_complete(self, timeout=5.0):
        deadline = monotonic() + timeout
        while not self.read_status_is_done_moving():
            if monotonic() >= deadline:
                raise MotionTimeoutError('STS3215 motion did not finish before timeout')
            time.sleep(0.01)

    def __enter__(self):
        self.connect()
        return self

    def __exit__(self, *args):
        self.disconnect()


atexit.register(STS3215Client.cleanup_open_clients)
