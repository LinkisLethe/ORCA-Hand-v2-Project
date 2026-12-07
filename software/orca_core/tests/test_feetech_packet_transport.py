"""Exercise real packet parsing with a serial-free byte stream."""
from unittest.mock import Mock

import pytest

from orca_core.hardware.feetech.port_handler import PortHandler
from orca_core.hardware.feetech.protocol_packet_handler import protocol_packet_handler
from orca_core.hardware.feetech.scservo_def import COMM_SUCCESS, COMM_RX_TIMEOUT


def packet(mid, data=(), error=0):
    body = [mid, len(data) + 2, error, *data]
    return bytes([255, 255, *body, (~sum(body)) & 255])


class ReplyPort:
    def __init__(self, reply):
        self.reply = reply
        self.buffer = bytearray(b'old reply')
        self.is_using = False
        self.ticks = 0

    def clearPort(self):
        self.buffer.clear()

    def writePort(self, request):
        self.buffer.extend(self.reply)
        return len(request)

    def readPort(self, size):
        assert size >= 0
        result = self.buffer[:size]
        del self.buffer[:size]
        return result

    def setPacketTimeout(self, size):
        self.ticks = 0

    def isPacketTimeout(self):
        self.ticks += 1
        return self.ticks > 30


@pytest.mark.parametrize('size', [1, 2, 15])
def test_read_skips_delayed_ack_and_other_motor(size):
    data = list(range(size))
    port = ReplyPort(packet(7) + packet(8, data) + packet(7, data))
    handler = protocol_packet_handler(port, 0)
    assert handler.readTxRx(7, 56, size) == (data, COMM_SUCCESS, 0)
    assert not port.is_using


def test_ack_alone_is_not_a_register_value():
    handler = protocol_packet_handler(ReplyPort(packet(7)), 0)
    assert handler.read1ByteTxRx(7, 40) == (0, COMM_RX_TIMEOUT, 0)


def test_short_hardware_fault_is_preserved_without_index_error():
    handler = protocol_packet_handler(ReplyPort(packet(7, error=4)), 0)
    value, result, error = handler.read2ByteTxRx(7, 9)
    assert result != COMM_SUCCESS
    assert error == 4


def test_split_read_also_skips_delayed_ack():
    handler = protocol_packet_handler(ReplyPort(packet(7) + packet(7, [52, 18])), 0)
    assert handler.read2ByteTx(7, 9) == COMM_SUCCESS
    assert handler.read2ByteRx(7) == (0x1234, COMM_SUCCESS, 0)


def test_write_does_not_accept_a_delayed_read_reply():
    handler = protocol_packet_handler(ReplyPort(packet(7, [0, 0]) + packet(7)), 0)
    assert handler.write1ByteTxRx(7, 40, 0) == (COMM_SUCCESS, 0)


def test_clear_port_discards_input_instead_of_flushing_output():
    port = PortHandler('unused')
    port.ser = Mock()
    port.clearPort()
    port.ser.reset_input_buffer.assert_called_once()
    port.ser.flush.assert_not_called()
