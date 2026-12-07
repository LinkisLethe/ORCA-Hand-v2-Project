"""A register-level serial fixture for legacy packet integration tests."""
from types import SimpleNamespace


class SerialServo:
    def __init__(self, client=None):
        self.client = client
        self.registers = {mid: {33: 1, 40: 0, 41: 30, 46: 0, 55: 1, 56: 2000, 62: 75, 69: 0} for mid in range(1, 18)}
        self.incoming = bytearray()
        self.writes = []
        self.timeout = 0

    @property
    def in_waiting(self):
        return len(self.incoming)

    def reset_input_buffer(self):
        self.incoming.clear()

    def flush(self):
        pass

    def read(self, size):
        result = bytes(self.incoming[:size])
        del self.incoming[:size]
        return result

    def reply(self, mid, payload=b''):
        body = bytes([mid, len(payload) + 2, 0]) + payload
        self.incoming.extend(b'\xff\xff' + body + bytes([~sum(body) & 255]))

    def store(self, mid, address, data):
        value = int.from_bytes(data, 'little')
        self.writes.append((mid, address, value))
        self.registers[mid][address] = value
        if address == 46:
            self.registers[mid][40] = 1
        if self.client is not None:
            self.client._torque_enabled[mid] = bool(self.registers[mid][40])

    def write(self, packet):
        assert packet[:2] == b'\xff\xff'
        assert sum(packet[2:]) & 255 == 255
        mid, _, instruction = packet[2:5]
        params = packet[5:-1]
        if instruction == 2:
            address, size = params
            registers = self.registers[mid]
            if address == 56:
                if self.client is not None:
                    from orca_core.hardware.sts3215_client import RAD_PER_COUNT
                    registers[56] = self.client._pos[mid] / RAD_PER_COUNT
                speed = registers[46]
                speed = -(speed & 32767) if speed & 32768 else speed
                if registers[40]:
                    registers[56] = (registers[56] + speed / 60) % 4096
                if self.client is not None:
                    self.client._pos[mid] = registers[56] * RAD_PER_COUNT
            self.reply(mid, round(registers[address]).to_bytes(size, 'little'))
        elif instruction == 3:
            self.store(mid, params[0], params[1:])
            self.reply(mid)
        elif instruction == 131:
            address, size = params[:2]
            for offset in range(2, len(params), size + 1):
                self.store(params[offset], address, params[offset + 1:offset + size + 1])
        else:
            raise AssertionError(f'Unexpected instruction {instruction}')
        return len(packet)


def attach_serial(hand):
    serial = SerialServo(hand.motor_client)
    hand.motor_client.port_handler = SimpleNamespace(ser=serial)
    return serial
