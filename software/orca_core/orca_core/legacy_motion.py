"""Working legacy controller, extracted from Desktop/robo test/test.py.

Serial transport and endpoint settings are injected. Position baselines are
sampled after mode/torque initialization, before nonzero commands.
"""
import struct
import time

from .hardware.feetech.protocol_packet_handler import (
    ERRBIT_ANGLE, ERRBIT_OVERELE, ERRBIT_OVERHEAT, ERRBIT_OVERLOAD, ERRBIT_VOLTAGE,
)
from .utils.ui_language import tr

SPEED = 60
STEP_TIMEOUT = 2.0
ACC = 30
COUNTS_PER_TURN = 4096
RETRIES = 3
MODE = 33
TORQUE = 40
ACCELERATION = 41
GOAL_SPEED = 46
MAX_MOTOR_SPEED = 0x7FFF  # GOAL_SPEED uses the high bit for direction.
LOCK = 55
GOAL_POSITION = 42
POSITION = 56
VOLTAGE = 62


class ServoAlarm(RuntimeError):
    def __init__(self, motor_id, status, joint_label=None):
        self.motor_id = motor_id
        self.status = status
        flags = {
            ERRBIT_VOLTAGE: 'Input voltage error',
            ERRBIT_ANGLE: 'Angle sensor error',
            ERRBIT_OVERHEAT: 'Overheating',
            ERRBIT_OVERELE: 'Overcurrent',
            ERRBIT_OVERLOAD: 'Overload',
        }
        reasons = [tr(label) for bit, label in flags.items() if bit & status]
        unknown = status & ~sum(flags)
        if unknown:
            reasons.append(tr('Unknown alarm bits {bits}').format(bits=f'0x{unknown:02X}'))
        motor = tr('Servo {motor_id}').format(motor_id=motor_id)
        code = tr('Alarm code {status}').format(status=status)
        details = ' / '.join(reasons) + f' ({code})'
        super().__init__(' · '.join(part for part in (motor, tr(joint_label), details) if part))


class LegacyBus:

    def __init__(self, serial):
        self.serial = serial

    def send(self, sid, instruction, params=b''):
        body = bytes([sid, len(params) + 2, instruction]) + params
        checksum = ~sum(body) & 255
        packet = b'\xff\xff' + body + bytes([checksum])
        self.serial.write(packet)
        self.serial.flush()

    def receive(self, sid, expected_size, timeout=0.08, *, register=None):
        deadline = time.monotonic() + timeout
        buffer = bytearray()
        while time.monotonic() < deadline:
            buffer.extend(self.serial.read(self.serial.in_waiting or 1))
            while len(buffer) >= 4:
                index = buffer.find(b'\xff\xff')
                if index < 0:
                    buffer[:] = buffer[-1:]
                    break
                if index > 0:
                    del buffer[:index]
                if len(buffer) < 4:
                    break
                packet_id = buffer[2]
                length = buffer[3]
                if length < 2 or length > 64:
                    del buffer[0]
                    continue
                packet_size = length + 4
                if len(buffer) < packet_size:
                    break
                packet = bytes(buffer[:packet_size])
                if sum(packet[2:]) & 255 != 255:
                    del buffer[0]
                    continue
                del buffer[:packet_size]
                if packet_id != sid:
                    continue
                error = packet[4]
                payload = packet[5:-1]
                if error != 0:
                    raise self.alarm(sid, error, register)
                if len(payload) != expected_size:
                    continue
                return payload
        return None

    def alarm(self, sid, status, register):
        return ServoAlarm(sid, status)

    def read_register(self, sid, address, size):
        for attempt in range(RETRIES):
            self.serial.reset_input_buffer()
            self.send(sid, 2, bytes([address, size]))
            result = self.receive(sid, size, register=address)
            if result is not None:
                return result
            time.sleep(0.01)
        raise RuntimeError(f'ID {sid}: Read register {address} failed')

    def read_byte(self, sid, address):
        return self.read_register(sid, address, 1)[0]

    def write_register(self, sid, address, data):
        self.serial.reset_input_buffer()
        self.send(sid, 3, bytes([address]) + data)
        self.receive(sid, 0, timeout=0.03, register=address)
        time.sleep(0.02)

    def write_byte(self, sid, address, value):
        self.write_register(sid, address, bytes([value]))

    def verify_byte(self, sid, address, expected):
        actual = self.read_byte(sid, address)
        if actual != expected:
            raise RuntimeError(f'ID {sid}: Register {address}, expected {expected}, got {actual}')

    def sync_write(self, address, size, values):
        if not values:
            return
        params = bytearray([address, size])
        for (sid, data) in values.items():
            params.append(sid)
            params.extend(data)
        self.serial.reset_input_buffer()
        self.send(254, 131, bytes(params))
        time.sleep(0.005)

    def sync_torque(self, ids, enabled):
        self.sync_write(TORQUE, 1, {sid: bytes([enabled]) for sid in ids})

    def sync_speed(self, ids, speed):
        if type(speed) is not int or abs(speed) > MAX_MOTOR_SPEED:
            raise ValueError('Speed cannot be encoded in the STS3215 speed register')
        raw = abs(speed) | (0x8000 if speed < 0 else 0)
        data = struct.pack('<H', raw)
        self.sync_write(GOAL_SPEED, 2, {sid: data for sid in ids})

    def set_mode(self, sid, target_mode):
        self.write_byte(sid, TORQUE, 0)
        self.verify_byte(sid, TORQUE, 0)
        current_mode = self.read_byte(sid, MODE)
        if current_mode != target_mode:
            self.write_byte(sid, LOCK, 0)
            self.verify_byte(sid, LOCK, 0)
            try:
                self.write_byte(sid, MODE, target_mode)
            finally:
                self.write_byte(sid, LOCK, 1)
        self.verify_byte(sid, MODE, target_mode)
        self.verify_byte(sid, LOCK, 1)

    def read_position(self, sid):
        data = self.read_register(sid, POSITION, 2)
        raw = struct.unpack('<H', data)[0]
        if raw & 32768:
            raw = -(raw & 32767)
        return raw % COUNTS_PER_TURN

def position_delta(previous, current):
    delta = current - previous
    if delta > 2048:
        delta -= 4096
    elif delta < -2048:
        delta += 4096
    return delta

class StepController:

    def __init__(self, bus, limits, *, check_direction=True):
        self.bus = bus
        self.limits = limits
        self.check_direction = check_direction
        self.modified = set()
        self.prepared = set()
        self.active = {}
        self.last_step = {}
        self.direction = 1
        self.started = 0.0
        self.continuous = False
        self.directions = {}
        self.speed = SPEED
        self.limited = set()
        self.slowed = set()
        self.start_positions = {}
        self.last_fault = None

    def prepare(self, ids):
        for motor_id in ids:
            if motor_id in self.prepared:
                continue
            voltage = self.bus.read_byte(motor_id, VOLTAGE) / 10
            if voltage < 6.5:
                raise RuntimeError(f'ID {motor_id}: Low voltage ({voltage:.1f}V)')
            self.modified.add(motor_id)
            self.bus.set_mode(motor_id, 1)
            self.bus.write_byte(motor_id, ACCELERATION, ACC)
            self.bus.sync_speed([motor_id], 0)
            self.bus.write_byte(motor_id, TORQUE, 1)
            self.bus.verify_byte(motor_id, TORQUE, 1)
            self.prepared.add(motor_id)

    def start(self, ids, direction, continuous=False, speed=None):
        self.last_fault = None
        self.continuous = continuous
        self.speed = SPEED if speed is None else speed
        self.limited.clear()
        self.slowed.clear()
        positions = {motor_id: self.bus.read_position(motor_id) for motor_id in ids}
        for (motor_id, position) in positions.items():
            arc = self.limits.arc_for(motor_id, self.directions)
            if arc is not None and self.limits.distance_to_limit(position, direction, arc) <= self.limits.MARGIN:
                self.limited.add(motor_id)
        ids = [motor_id for motor_id in ids if motor_id not in self.limited]
        self.prepare(ids)
        # Mode changes and torque engagement can shift a tendon-loaded joint.
        # That displacement preceded our command, so it is not evidence of
        # reversed motion. Recheck limits at the new baseline before starting.
        for motor_id in ids:
            positions[motor_id] = self.bus.read_position(motor_id)
            arc = self.limits.arc_for(motor_id, self.directions)
            if arc is not None and self.limits.distance_to_limit(positions[motor_id], direction, arc) <= self.limits.MARGIN:
                self.limited.add(motor_id)
        ids = [motor_id for motor_id in ids if motor_id not in self.limited]
        self.start_positions = {motor_id: positions[motor_id] for motor_id in ids}
        self.active = {motor_id: [positions[motor_id], 0] for motor_id in ids}
        self.last_step = {motor_id: 0 for motor_id in positions}
        self.direction = direction
        self.started = time.monotonic()
        for motor_id in ids:
            arc = self.limits.arc_for(motor_id, self.directions)
            if arc is not None and self.limits.distance_to_limit(positions[motor_id], direction, arc) < self.limits.MARGIN + self.speed * 0.5 + len(ids) * 5:
                self.slowed.add(motor_id)
        self.bus.sync_speed([i for i in ids if i not in self.slowed], self.speed * direction)
        self.bus.sync_speed(sorted(self.slowed), min(30, self.speed) * direction)

    def poll(self):
        for motor_id in list(self.active):
            if not self.continuous and time.monotonic() - self.started > STEP_TIMEOUT:
                raise RuntimeError(f'ID {motor_id}: Step timed out')
            state = self.active[motor_id]
            position = self.bus.read_position(motor_id)
            state[1] += position_delta(state[0], position)
            state[0] = position
            self.last_step[motor_id] = state[1]
            if self.check_direction and state[1] * self.direction < -3:
                self.last_fault = dict(motor=motor_id, command_direction=self.direction,
                    start_position=self.start_positions[motor_id], position=position,
                    delta_counts=state[1], elapsed_s=time.monotonic() - self.started,
                    speed_command=self.speed)
                self.halt()
                raise RuntimeError(f'ID {motor_id}: Unexpected movement direction '
                    f'(command {self.direction:+d}, encoder {self.start_positions[motor_id]} -> {position}, '
                    f'delta {state[1]:+d} counts); stopped')
            arc = self.limits.arc_for(motor_id, self.directions)
            if arc is not None:
                distance = self.limits.distance_to_limit(position, self.direction, arc)
                if distance <= self.limits.MARGIN:
                    self.bus.sync_speed([motor_id], 0)
                    self.limited.add(motor_id)
                    del self.active[motor_id]
                    continue
                if distance < self.limits.MARGIN + self.speed * 0.5 + len(self.active) * 5 and motor_id not in self.slowed:
                    self.bus.sync_speed([motor_id], min(30, self.speed) * self.direction)
                    self.slowed.add(motor_id)
            if not self.continuous and state[1] * self.direction >= round(COUNTS_PER_TURN / 360):
                self.bus.sync_speed([motor_id], 0)
                del self.active[motor_id]
        return bool(self.active)

    def halt(self):
        if self.active:
            self.bus.sync_speed(sorted(self.active), 0)
        self.active.clear()
        self.continuous = False

    def stop(self):
        if not self.modified:
            return
        errors = []
        try:
            self.bus.sync_speed(sorted(self.modified), 0)
        finally:
            for motor_id in sorted(self.modified):
                try:
                    self.bus.write_byte(motor_id, TORQUE, 0)
                    self.bus.verify_byte(motor_id, TORQUE, 0)
                except Exception as exc:
                    errors.append(f'{motor_id} ({exc})')
            self.active.clear()
            if errors:
                raise RuntimeError('Torque release unconfirmed for motors: ' + ', '.join(errors))
