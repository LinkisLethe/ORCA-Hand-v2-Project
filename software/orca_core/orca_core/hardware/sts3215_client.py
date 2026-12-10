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
from collections import deque
from ..utils.timing import monotonic

import numpy as np

from ..constants import POSITION, STS3215
from .feetech import COMM_SUCCESS, GroupSyncWrite, PortHandler
from .feetech.sms_sts import sms_sts
from .motor_client import MotorClient, MotorError, MotorRead, MotionTimeoutError
from .motor_load_protection import LoadProtectionMixin

RAD_PER_COUNT = 2 * math.pi / 4096
MODEL_NUMBER = 777  # model bytes 9, 3, little-endian
CONNECT_SETTLE_S = 0.1
CONNECT_ATTEMPTS = 3
CONNECT_RETRY_S = 0.05
logger = logging.getLogger(__name__)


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
        self.register_trace = deque(maxlen=80)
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
                time.sleep(CONNECT_SETTLE_S)
                self._flush_input_buffer()
                # Read-only validation: never energize or change EEPROM here.
                for mid in self.motor_ids:
                    self._identify_motor(mid)
                self._connected = True
                self.OPEN_CLIENTS.add(self)
            except Exception:
                if self.port_handler.is_open:
                    self.port_handler.closePort()
                raise

    def _identify_motor(self, mid):
        for attempt in range(1, CONNECT_ATTEMPTS + 1):
            model, result, error = self.packet_handler.ping(mid)
            if result == COMM_SUCCESS and model == MODEL_NUMBER and not error:
                return
            reason = (f'transport={result} ({self.packet_handler.getTxRxResult(result)}), '
                      f'model={model}, device_error={error}')
            logger.warning('STS3215 identification failed: port=%s baud=%s motor=%s attempt=%s/%s %s',
                           self.port_name, self.baudrate, mid, attempt, CONNECT_ATTEMPTS, reason)
            # A valid reply from a different model or a faulted device is not
            # a transient transport failure. Never retry it into acceptance.
            if result == COMM_SUCCESS or attempt == CONNECT_ATTEMPTS:
                raise MotorError(f'Motor {mid} did not identify as STS3215 on {self.port_name}: {reason}')
            time.sleep(CONNECT_RETRY_S)
            self._flush_input_buffer()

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

    def prepare_commissioning_mode(self, motor_id, allow_change=False, bounds=None):
        """Explicit commissioning action; torque off, optional mode write, readback.

        No zero offset is changed. Explicit consent also permits repairing a
        hardware interval that cannot cover the reviewed trial bounds.
        """
        self._validate_ids([motor_id])
        self.check_connected()
        with self._bus_lock:
            if self.set_torque_enabled([motor_id], False) or not self._load_torque_is_off(motor_id):
                raise MotorError('Cannot verify torque release before mode setup')
            value = self._read_byte(motor_id, 33)
            if value is None:
                raise MotorError('Cannot read operating mode')
            change_range = False
            if bounds is not None:
                low, high = bounds
                if any(type(v) is not int for v in bounds) or not 0 <= low < high <= 4095:
                    raise MotorError('Invalid commissioning hardware interval')
                values = []
                for address in (9, 11):
                    current = self._require_register(motor_id, address, 2)
                    values.append(current)
                change_range = not (values[0] < values[1] and values[0] <= low < high <= values[1])
            if value == 0 and not change_range:
                return
            if not allow_change:
                raise MotorError(f'Motor {motor_id}: mode {value}, hardware range needs setup={change_range}; select Allow position-mode / hardware-range setup, then start again')
            def write(address, data):
                result, error = self.packet_handler.write1ByteTxRx(motor_id, address, data)
                if result != COMM_SUCCESS or error or self._read_byte(motor_id, address) != data:
                    raise MotorError(f'Mode setup readback failed at register {address}')
            try:
                write(55, 0)
                if change_range:
                    for address, expected in ((9, 0), (11, high), (9, low)):
                        result, error = self.packet_handler.write2ByteTxRx(motor_id, address, expected)
                        actual = self._require_register(motor_id, address, 2)
                        if result != COMM_SUCCESS or error or actual != expected:
                            raise MotorError(f'Hardware range readback failed at register {address}')
                if value != 0:
                    write(33, 0)
            finally:
                write(55, 1)
            if not self._load_torque_is_off(motor_id):
                raise MotorError('Torque state changed during mode setup')

    def prepare_manual_velocity(self, motor_id, allow_change=False):
        """Use the original UI's mode-1 setup without changing angle limits."""
        self._validate_ids([motor_id])
        self.check_connected()
        with self._bus_lock:
            if self.set_torque_enabled([motor_id], False):
                raise MotorError(f'Motor {motor_id}: torque-off write failed before velocity setup')
            self.require_torque_off(motor_id, 'before velocity setup')
            voltage = self._require_register(motor_id, 62, 1) / 10
            if voltage < 6.5:
                raise MotorError(f'Motor {motor_id}: low voltage ({voltage:.1f} V)')
            mode = self._require_register(motor_id, 33, 1)

            def write(address, value):
                result, error = self.packet_handler.write1ByteTxRx(motor_id, address, value)
                self.register_trace.append(dict(operation='write', motor=motor_id, address=address,
                                                value=value, transport=result, status=error))
                # The working original UI waits 20 ms after each register write.
                time.sleep(0.02)
                if result != COMM_SUCCESS or error or self._require_register(motor_id, address, 1) != value:
                    raise MotorError(f'Motor {motor_id}: velocity setup readback failed at register {address}')

            if mode != 1:
                if not allow_change:
                    raise MotorError('Allow velocity-mode setup before starting manual control')
                try:
                    write(55, 0)
                    write(33, 1)
                finally:
                    write(55, 1)
            try:
                write(41, 30)
                self.write_manual_velocity(motor_id, 0)
                self.verify_manual_velocity(motor_id, 0)
            finally:
                # Hardware testing showed torque becomes enabled during this
                # zero-speed setup, without an explicit torque-enable packet.
                # Release after these writes, including failed readbacks.
                if self.set_torque_enabled([motor_id], False):
                    raise MotorError(f'Motor {motor_id}: torque-off write failed after velocity setup')
            self.require_torque_off(motor_id, 'after velocity setup')

    def require_torque_off(self, motor_id, stage):
        value = self._require_register(motor_id, 40, 1)
        if value != 0:
            raise MotorError(f'Motor {motor_id}: torque register 40={value}, expected 0 {stage}')

    def write_manual_velocity(self, motor_id, speed):
        """Signed counts/s for supervised mode-1 steps; zero always permits stop."""
        self._validate_ids([motor_id])
        if type(speed) is not int or not -300 <= speed <= 300:
            raise ValueError('Manual velocity must be an integer in -300..300')
        with self._bus_lock:
            if speed:
                self._check_load_permission([motor_id])
            raw = abs(speed) | (0x8000 if speed < 0 else 0)
            self._sync_write(46, 2, {motor_id: self._word(raw)})
            # Match the original broadcast-write settling interval.
            time.sleep(0.005)

    def verify_manual_velocity(self, motor_id, speed):
        with self._bus_lock:
            expected = abs(speed) | (0x8000 if speed < 0 else 0)
            for address, value in ((33, 1), (41, 30), (46, expected)):
                size = 2 if address == 46 else 1
                if self._require_register(motor_id, address, size) != value:
                    raise MotorError(f'Motor {motor_id}: manual velocity readback failed at register {address}')

    def verify_commissioning_settings(self, motor_id, position, torque, speed):
        """Read back SRAM budgets and goal before a commissioning step."""
        self._validate_ids([motor_id])
        with self._bus_lock:
            for address, expected in ((42, position), (44, 0), (46, speed), (48, torque)):
                value = self._require_register(motor_id, address, 2)
                if value != expected:
                    raise MotorError(f'Commissioning setting readback failed at register {address}')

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

    def try_read_position_counts(self, motor_id):
        """One display-only, non-queued read of the current raw position."""
        if not self._bus_lock.acquire(blocking=False):
            return None
        try:
            if not self.is_connected:
                return None
            value, result, error = self.packet_handler.read2ByteTxRx(motor_id, 56)
            if result != COMM_SUCCESS or error:
                self._flush_input_buffer()
                return None
            return self.packet_handler.scs_tohost(value, 15) % 4096
        finally:
            self._bus_lock.release()

    def read_commissioning_feedback(self, motor_id):
        """Return fresh selected-motor feedback; unrelated replies cannot mask it."""
        self._validate_ids([motor_id])
        self.check_connected()
        with self._bus_lock:
            for _ in range(3):
                data, result, error = self.packet_handler.readTxRx(motor_id, 56, 15)
                if error or (result == COMM_SUCCESS and len(data) == 15):
                    break
                self._flush_input_buffer()
            if result != COMM_SUCCESS or len(data) != 15 or error:
                self._flush_input_buffer()
                raise MotorError(f'Motor {motor_id} feedback failed (transport={result}, status={error})')
            position, speed, current = [self.packet_handler.scs_tohost(data[n] | data[n + 1] << 8, 15)
                                        for n in (0, 2, 13)]
            self._observe_load(motor_id, position * RAD_PER_COUNT, current * 6.5, monotonic())
            return position, speed, current * 6.5

    def _load_torque_is_off(self, mid):
        value, result, error = self._read_register(mid, 40, 1)
        return result == COMM_SUCCESS and error == 0 and value == 0

    def _read_register(self, mid, address, size):
        """Retry transport failures only; never retry away a servo error."""
        reader = (self.packet_handler.read1ByteTxRx if size == 1
                  else self.packet_handler.read2ByteTxRx)
        with self._bus_lock:
            for _ in range(3):
                value, result, error = reader(mid, address)
                self.register_trace.append(dict(operation='read', motor=mid, address=address,
                                                value=value, transport=result, status=error))
                if result == COMM_SUCCESS or error:
                    return value, result, error
                self._flush_input_buffer()
                time.sleep(0.01)
            return value, result, error

    def _require_register(self, mid, address, size):
        value, result, error = self._read_register(mid, address, size)
        if result != COMM_SUCCESS or error:
            raise MotorError(f'Motor {mid}: register {address} read failed '
                             f'(transport={result}, status={error})')
        return value

    def _read_byte(self, mid, address):
        value, result, error = self._read_register(mid, address, 1)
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
