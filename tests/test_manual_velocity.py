"""Manual wire contract and stop behavior, without opening a serial port."""
from unittest.mock import Mock

import pytest

from orca_core.hardware.sts3215_client import STS3215Client, RAD_PER_COUNT
from tests.test_commissioning import hand, session


def driver(mode=0):
    client = STS3215Client([8], 'unused')
    client.check_connected = Mock()
    client.set_torque_enabled = Mock(return_value=[])
    client._load_torque_is_off = Mock(return_value=True)
    registers = {33: mode, 40: 0, 41: 0, 46: 0, 55: 1, 62: 75}
    writes = []
    def write(mid, address, value):
        writes.append((mid, address, value))
        registers[address] = value
        return 0, 0
    def sync(address, length, plan):
        assert length == 2
        value = plan[8][0] | plan[8][1] << 8
        writes.append((8, address, value))
        registers[address] = value
    client.packet_handler.write1ByteTxRx = write
    client.packet_handler.read1ByteTxRx = lambda mid, address: (registers[address], 0, 0)
    client.packet_handler.read2ByteTxRx = lambda mid, address: (registers[address], 0, 0)
    client._sync_write = sync
    return client, registers, writes


def test_velocity_setup_matches_original_register_sequence_without_position_limits():
    client, registers, writes = driver()
    client.prepare_manual_velocity(8, True)
    assert writes == [(8, 55, 0), (8, 33, 1), (8, 55, 1), (8, 41, 30), (8, 46, 0)]
    assert client.set_torque_enabled.call_count == 2
    assert all(call.args == ([8], False) for call in client.set_torque_enabled.call_args_list)
    assert registers[55] == 1
    assert not {9, 11, 42, 44, 48} & {address for _, address, _ in writes}
    client.write_manual_velocity(8, -60)
    client.verify_manual_velocity(8, -60)
    assert writes[-1] == (8, 46, 0x803C)


def test_velocity_setup_preserves_existing_mode_and_rejects_low_voltage():
    client, registers, writes = driver(1)
    client.prepare_manual_velocity(8)
    assert writes == [(8, 41, 30), (8, 46, 0)]
    writes.clear()
    registers[62] = 60
    with pytest.raises(Exception, match='low voltage'):
        client.prepare_manual_velocity(8)
    assert writes == []


def test_torque_read_failure_is_not_reported_as_a_changed_torque_state():
    client, _, _ = driver(1)
    client._flush_input_buffer = Mock()
    client.packet_handler.read1ByteTxRx = Mock(return_value=(0, -7, 0))
    with pytest.raises(Exception, match=r'register 40 read failed .*transport=-7'):
        client.require_torque_off(8, 'after velocity setup')
    assert len(client.register_trace) == 3
    client.packet_handler.read1ByteTxRx = Mock(return_value=(1, 0, 0))
    with pytest.raises(Exception, match='torque register 40=1, expected 0'):
        client.require_torque_off(8, 'after velocity setup')


def test_original_write_settling_intervals_are_preserved(monkeypatch):
    import orca_core.hardware.sts3215_client as module
    waits = []
    monkeypatch.setattr(module.time, 'sleep', waits.append)
    client, _, _ = driver(1)
    client.prepare_manual_velocity(8)
    assert 0.02 in waits
    assert 0.005 in waits


def test_zero_speed_setup_that_enables_torque_is_released_afterward():
    client, registers, _ = driver(1)
    def torque(ids, enabled, **kwargs):
        registers[40] = int(enabled)
        return []
    client.set_torque_enabled.side_effect = torque
    original = client._sync_write
    def enabling_sync(address, size, plan):
        original(address, size, plan)
        registers[40] = 1
    client._sync_write = enabling_sync
    client.prepare_manual_velocity(8)
    assert registers[40] == 0
    assert registers[46] == 0
    assert all(call.args[1] is False for call in client.set_torque_enabled.call_args_list)


def test_cancel_after_zero_speed_auto_enable_still_releases(hand):
    trial = session(hand)
    trial.prepare()
    checks = iter([False, True])
    trial.step(1, lambda: next(checks))
    assert not hand.motor_client._torque_enabled[2]
    assert hand.motor_client._manual_velocity[2] == 0


def test_mode_setup_failure_relocks_eeprom_with_torque_off():
    client, registers, writes = driver()
    original = client.packet_handler.write1ByteTxRx
    client.packet_handler.write1ByteTxRx = lambda mid, addr, value: (-1, 0) if addr == 33 else original(mid, addr, value)
    with pytest.raises(Exception, match='register 33'):
        client.prepare_manual_velocity(8, True)
    assert registers[55] == 1
    assert all(not call.args[1] for call in client.set_torque_enabled.call_args_list)


def test_zero_speed_remains_available_after_a_fault():
    client, _, writes = driver(1)
    client._latch_load_fault(8, 'test_fault', 1)
    with pytest.raises(Exception, match='latched'):
        client.write_manual_velocity(8, 60)
    client.write_manual_velocity(8, 0)
    assert writes[-1] == (8, 46, 0)


def test_opposite_movement_stops_and_latches(hand):
    trial = session(hand)
    trial.prepare()
    trial.step(1)
    hand.motor_client._manual_sample_period = 0
    hand.motor_client._pos[2] = 1995 * RAD_PER_COUNT
    with pytest.raises(RuntimeError, match='unexpected_movement_direction'):
        trial.tick()
    trial.release()
    assert not hand.motor_client._torque_enabled[2]
    assert hand.motor_client._manual_velocity[2] == 0


def test_stop_mid_step_zeros_speed_and_releases_torque(hand):
    trial = session(hand)
    trial.prepare()
    trial.step(-1)
    trial.tick()
    assert trial.target is not None
    trial.release()
    assert trial.target is None
    assert hand.motor_client._manual_velocity[2] == 0
    assert not hand.motor_client._torque_enabled[2]


def test_failed_zero_speed_still_attempts_torque_release(hand):
    trial = session(hand)
    trial.prepare()
    trial.step(1)
    hand.motor_client.write_manual_velocity = Mock(side_effect=OSError('No speed ACK'))
    trial.release()
    assert not hand.motor_client._torque_enabled[2]


def test_slow_feedback_has_two_seconds_instead_of_point_eight(hand):
    from orca_core.utils.timing import monotonic
    trial = session(hand)
    trial.prepare()
    trial.step(1)
    hand.motor_client._manual_sample_period = 0
    trial.started = monotonic() - 1.0
    trial.tick()
    assert trial.target == 2011
    trial.started = monotonic() - 2.1
    with pytest.raises(RuntimeError, match='timeout_or_stall'):
        trial.tick()
    assert not hand.motor_client._torque_enabled[2]


def test_hold_stall_releases_torque_and_latches(hand):
    from orca_core.utils.timing import monotonic
    trial = session(hand)
    trial.prepare()
    trial.start_hold(1)
    hand.motor_client._manual_sample_period = 0
    trial.started = monotonic() - 2.1
    with pytest.raises(RuntimeError, match='hold_timeout_or_stall'):
        trial.tick()
    assert 2 in hand.motor_client.load_faults
    assert not hand.motor_client._torque_enabled[2]


def test_hold_current_cutoff_remains_active(hand):
    trial = session(hand)
    trial.prepare()
    trial.start_hold(1)
    hand.motor_client._cur[2] = 180
    with pytest.raises(RuntimeError, match='current_cutoff'):
        trial.tick()
    assert not hand.motor_client._torque_enabled[2]


def test_hold_release_during_feedback_never_sends_the_higher_speed(hand):
    trial = session(hand)
    trial.prepare()
    trial.start_hold(1)
    writer = Mock(wraps=hand.motor_client.write_manual_velocity)
    hand.motor_client.write_manual_velocity = writer
    trial.tick(cancelled=lambda: True)
    assert all(call.args[1] == 0 for call in writer.call_args_list)
    assert not hand.motor_client._torque_enabled[2]
