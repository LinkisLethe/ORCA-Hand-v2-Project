"""Offline bus-contract tests: no serial devices are opened."""
from dataclasses import replace
from threading import Thread
from unittest.mock import Mock

import numpy as np
import pytest

from orca_core.hardware import sts3215_client as module
from orca_core.hardware.motor_client import MotorError, MotionTimeoutError
from orca_core.hardware.motor_factory import create_motor_client, create_mock_motor_client
from orca_core.hardware.sts3215_client import RAD_PER_COUNT, STS3215Client
from orca_core.hand_config import OrcaHandConfig
from orca_core import MockOrcaHand, OrcaHand


@pytest.fixture
def bus(monkeypatch):
    port = Mock(is_open=False, is_using=False)
    def open_port():
        port.is_open = True
        return True
    port.openPort.side_effect = open_port
    port.closePort.side_effect = lambda: setattr(port, 'is_open', False)
    monkeypatch.setattr(module, 'PortHandler', lambda _: port)
    packets = []
    class Writer:
        def __init__(self, handler, address, length):
            self.address, self.length, self.data = address, length, {}
        def addParam(self, mid, data):
            self.data[mid] = data
            return True
        def txPacket(self):
            packets.append((self.address, self.length, dict(self.data)))
            return 0
        def clearParam(self):
            self.data.clear()
    monkeypatch.setattr(module, 'GroupSyncWrite', Writer)
    client = create_motor_client('sts3215', [2, 3], 'fake', 1_000_000)
    client.packet_handler.ping = Mock(return_value=(777, 0, 0))
    client.packet_handler.write1ByteTxRx = Mock(return_value=(0, 0))
    client.packet_handler.read1ByteTxRx = Mock(return_value=(0, 0, 0))
    client.connect()
    yield client, packets
    client.disconnect()


def test_connect_and_mode_check_do_not_write(bus):
    client, packets = bus
    client.set_operating_mode([2, 3], 3)
    client.packet_handler.write1ByteTxRx.assert_not_called()
    assert not packets
    assert client.read_current_limits() == {2: None, 3: None}


def test_live_view_read_yields_to_bus_owner_and_sends_no_motor_writes(bus):
    client, packets = bus
    client.packet_handler.read2ByteTxRx = Mock(return_value=(32769, 0, 0))
    results = []
    with client._bus_lock:
        display = Thread(target=lambda: results.append(client.try_read_position_counts(2)))
        display.start()
        display.join(timeout=1)
        assert results == [None]
        client.packet_handler.read2ByteTxRx.assert_not_called()
    assert client.try_read_position_counts(2) == 4095
    client.packet_handler.read2ByteTxRx.assert_called_once_with(2, 56)
    client.packet_handler.read2ByteTxRx.return_value = (2000, 0, 1)
    assert client.try_read_position_counts(2) is None
    client.packet_handler.write1ByteTxRx.assert_not_called()
    assert not packets


@pytest.mark.parametrize('mode', [0, 1, 4, 5])
def test_unsupported_modes_fail_before_writes(bus, mode):
    client, packets = bus
    with pytest.raises(ValueError):
        client.set_operating_mode([2], mode)
    client.packet_handler.write1ByteTxRx.assert_not_called()
    assert not packets


def test_wrong_device_mode_is_not_silently_rewritten(bus):
    client, _ = bus
    client.packet_handler.read1ByteTxRx.return_value = (1, 0, 0)
    with pytest.raises(MotorError):
        client.set_operating_mode([2], 3)
    client.packet_handler.write1ByteTxRx.assert_not_called()


def test_register_payloads_and_current_is_never_written(bus):
    client, packets = bus
    client.write_desired_current([2], [500])
    assert not packets
    client.write_desired_pos([2], np.array([2048 * RAD_PER_COUNT]))
    client.write_profile_velocity([2], [1000])
    client.write_torque_limit([2], [250])
    assert packets == [(42, 2, {2: [0, 8]}),
                       (44, 4, {2: [0, 0, 232, 3]}),
                       (48, 2, {2: [250, 0]})]


@pytest.mark.parametrize('values', [[float('nan')], [float('inf')], [1, 2]])
def test_bad_positions_send_nothing(bus, values):
    client, packets = bus
    with pytest.raises(ValueError):
        client.write_desired_pos([2], values)
    assert not packets


def test_unknown_ids_and_partial_invalid_batch_send_nothing(bus):
    client, packets = bus
    for ids, values in [([99], [0]), ([2, 2], [0, 0]), ([2, 3], [0, np.nan])]:
        with pytest.raises(ValueError):
            client.write_desired_pos(ids, values)
    with pytest.raises(ValueError):
        client.write_torque_limit([2, 3], [250, 1001])
    with pytest.raises(ValueError):
        client.write_desired_current([2], [-1])
    assert not packets


def test_limits_are_atomic_and_apply_to_each_motor(bus):
    client, packets = bus
    client.set_position_limits_counts({2: (1600, 3000), 3: (700, 3000)})
    with pytest.raises(ValueError):
        client.set_position_limits_counts({2: (100, 200), 3: (300, 200)})
    client.write_desired_pos([2, 3], [-10, 10])
    assert packets == [(42, 2, {2: [64, 6], 3: [184, 11]})]
    with pytest.raises(ValueError):
        client.set_position_limits_counts({2: (1600, 3000)})


def test_feedback_units_and_stale_cache(bus):
    client, _ = bus
    data = [0] * 15
    data[0:4] = [0, 8, 100, 128]  # 2048 counts, sign-magnitude -100 counts/s
    data[13:15] = [10, 0]
    client.packet_handler.readTxRx = Mock(return_value=(data, 0, 0))
    state = client.read_position_velocity_current()
    assert client.last_read_ok
    np.testing.assert_allclose(state.position, np.pi)
    np.testing.assert_allclose(state.velocity, -100 * RAD_PER_COUNT)
    np.testing.assert_allclose(state.current, 65)
    state.position[:] = 999
    client.packet_handler.readTxRx.return_value = ([], -1, 0)
    stale = client.read_position_velocity_current()
    assert not client.last_read_ok
    np.testing.assert_allclose(stale.position, np.pi)
    assert client.port_handler.ser.reset_input_buffer.called


def test_temperature_failure_and_motion_timeout(bus):
    client, _ = bus
    client.packet_handler.read1ByteTxRx.return_value = (0, -1, 0)
    assert np.isnan(client.read_temperature()).all()
    assert client.read_hardware_error(2) is None
    with pytest.raises(MotionTimeoutError):
        client.wait_for_motion_complete(timeout=0)


def test_torque_failures_are_returned(bus):
    client, _ = bus
    client.packet_handler.write1ByteTxRx.side_effect = [(0, 0), (-1, 0)]
    assert client.set_torque_enabled([2, 3], True, retries=0) == [3]
    client.packet_handler.write1ByteTxRx.side_effect = None


def test_register_reads_retry_transport_and_preserve_servo_fault(bus):
    client, _ = bus
    reader = client.packet_handler.read1ByteTxRx
    reader.side_effect = [(0, -7, 0), (0, -6, 0), (0, 0, 0)]
    assert client._load_torque_is_off(7)
    assert reader.call_count == 3
    reader.reset_mock()
    reader.side_effect = [(0, -7, 4), (0, 0, 0)]
    assert not client._load_torque_is_off(7)
    assert reader.call_count == 1
    reader.side_effect = None


def test_hardware_limits_retry_without_eeprom_write(bus):
    client, _ = bus
    client.packet_handler.read2ByteTxRx = Mock(side_effect=[(0, -7, 0), (0, 0, 0), (4095, 0, 0)])
    client.prepare_commissioning_mode(2, True, (1500, 3000))
    assert client.packet_handler.read2ByteTxRx.call_count == 3
    assert all(call.args[1] == 40 for call in client.packet_handler.write1ByteTxRx.call_args_list)


def test_failed_register_read_identifies_motor_address_and_transport(bus):
    client, _ = bus
    client.packet_handler.read2ByteTxRx = Mock(return_value=(0, -7, 0))
    with pytest.raises(MotorError, match=r'Motor 2: register 9 read failed .*transport=-7'):
        client.prepare_commissioning_mode(2, True, (1500, 3000))
    assert client.packet_handler.read2ByteTxRx.call_count == 3


def test_model_mismatch_closes_port(bus):
    client, _ = bus
    client.disconnect()
    client.packet_handler.ping.return_value = (4106, 0, 0)
    with pytest.raises(MotorError):
        client.connect()
    assert not client.is_connected
    assert client not in client.OPEN_CLIENTS


def test_connect_retries_only_failed_motor_after_settle(bus, monkeypatch, caplog):
    client, packets = bus
    client.disconnect()
    client.packet_handler.write1ByteTxRx.reset_mock()
    client.packet_handler.ping.reset_mock()
    client.packet_handler.ping.side_effect = [(777, 0, 0), (0, -3001, 0), (777, 0, 0)]
    sleeps = Mock()
    monkeypatch.setattr(module.time, 'sleep', sleeps)
    client.connect()
    assert [call.args[0] for call in client.packet_handler.ping.call_args_list] == [2, 3, 3]
    assert [call.args[0] for call in sleeps.call_args_list] == [module.CONNECT_SETTLE_S, module.CONNECT_RETRY_S]
    assert 'motor=3 attempt=1/3' in caplog.text
    assert 'transport=-3001' in caplog.text
    assert client.is_connected
    client.packet_handler.write1ByteTxRx.assert_not_called()
    assert not packets


@pytest.mark.parametrize('reply,attempts', [((0, -3001, 0), 3), ((4106, 0, 0), 1), ((777, 0, 4), 1)])
def test_connect_failure_is_bounded_and_closes_port(bus, monkeypatch, caplog, reply, attempts):
    client, _ = bus
    client.disconnect()
    client.packet_handler.write1ByteTxRx.reset_mock()
    client.packet_handler.ping.reset_mock()
    client.packet_handler.ping.return_value = reply
    monkeypatch.setattr(module.time, 'sleep', lambda _: None)
    with pytest.raises(MotorError, match='Motor 2.*fake.*transport='):
        client.connect()
    assert client.packet_handler.ping.call_count == attempts
    assert not client.is_connected
    assert not client.port_handler.is_open
    assert client not in client.OPEN_CLIENTS
    assert 'motor=2' in caplog.text
    client.packet_handler.write1ByteTxRx.assert_not_called()


def test_probe_is_read_only_and_checks_model(bus, monkeypatch):
    client, _ = bus
    client.disconnect()
    client.packet_handler.write1ByteTxRx.reset_mock()
    monkeypatch.setattr(module, 'sms_sts', lambda _: client.packet_handler)
    assert STS3215Client.probe('fake', 1_000_000, [2, 3])
    client.packet_handler.write1ByteTxRx.assert_not_called()
    client.packet_handler.ping.return_value = (4106, 0, 0)
    assert not STS3215Client.probe('fake', 1_000_000, [2, 3])


def test_mock_matches_real_limits_modes_and_current_contract():
    client = create_mock_motor_client('sts3215', [2], 'mock', 1_000_000)
    with client:
        client.set_position_limits_counts({2: (1600, 3000)})
        client.write_desired_pos([2], [0])
        assert client.read_position_velocity_current().position[0] == 1600 * RAD_PER_COUNT
        client.write_desired_current([2], [500])
        assert client.read_current_limits() == {2: None}
        assert client.read_position_velocity_current().current[0] == 0
        with pytest.raises(ValueError):
            client.set_operating_mode([2], 5)
        client.write_torque_limit([2], [250])
        assert client._torque_limits[2] == 250


def test_config_accepts_driver_and_resolves_unused_currents():
    config = OrcaHandConfig.from_config_path()
    config = replace(config, motor_type='sts3215', control_mode='position',
                     max_current='default', calibration_current='default',
                     wrist_calibration_current='default')
    resolved = config.with_family_currents(STS3215Client)
    resolved.validate_config()
    assert resolved.max_current == 0
    with pytest.raises(ValueError):
        replace(config, control_mode='current_based_position')


def test_hand_connects_with_mock_sts_and_initialization_guard_precedes_torque():
    config = replace(OrcaHandConfig.from_config_path(), motor_type='sts3215',
                     control_mode='position', max_current='default',
                     calibration_current='default', wrist_calibration_current='default')
    hand = MockOrcaHand(config=config)
    try:
        success, message = hand.connect()
        assert success, message
        assert hand.motor_client.motor_type == 'sts3215'
        hand.set_control_mode('position')
        hand.set_max_current(0)
        assert not any(hand.motor_client._torque_enabled.values())
        # init_joints must reject a required automatic calibration before any I/O.
        subject = Mock(calibrated=False, _motor_client=hand.motor_client)
        with pytest.raises(ValueError, match='manual calibration'):
            OrcaHand.init_joints(subject)
        subject.enable_torque.assert_not_called()
        subject.set_control_mode.assert_not_called()
    finally:
        hand.disconnect()


def test_sync_write_error_propagates(bus, monkeypatch):
    client, _ = bus
    writer = Mock()
    writer.addParam.return_value = True
    writer.txPacket.return_value = -1
    monkeypatch.setattr(module, 'GroupSyncWrite', lambda *args: writer)
    with pytest.raises(MotorError, match='sync write failed'):
        client.write_desired_pos([2], [1])
    writer.clearParam.assert_called_once()
    assert client.port_handler.ser.reset_input_buffer.called


def test_failed_port_open_does_not_mask_original_error(bus):
    client, _ = bus
    client.disconnect()
    client.port_handler.openPort.side_effect = OSError('port unavailable')
    client.port_handler.closePort.reset_mock()
    with pytest.raises(OSError, match='port unavailable'):
        client.connect()
    client.port_handler.closePort.assert_not_called()
    assert client not in client.OPEN_CLIENTS
