"""Synthetic load traces and fake-bus protection tests; thresholds are test data."""
from dataclasses import replace
import threading
import time
from unittest.mock import Mock

import pytest

from orca_core.hardware.motor_load_protection import LoadDetector, LoadProtectionConfig
from orca_core.utils.timing import monotonic
from orca_core.hardware.motor_client import MotorError
from orca_core.hardware.motor_factory import create_mock_motor_client
from tests.test_sts3215_client import bus  # shared fake bus, never opens a port


@pytest.fixture
def profile():
    return LoadProtectionConfig(
        warning_current_ma=100, sustained_current_ma=300, peak_current_ma=600,
        rise_rate_ma_s=400, stall_current_ma=150, stall_motion_rad=0.01,
        position_error_rad=0.02, filter_tau_s=0.01, sustained_s=0.2,
        rise_s=0.1, stall_s=0.2, startup_s=0.1, stale_s=1,
    )


def test_required_thresholds_and_validation(profile):
    with pytest.raises(TypeError):
        LoadProtectionConfig()
    for field in vars(profile):
        for value in (0, -1, float('nan'), float('inf'), True, '100', None):
            with pytest.raises(ValueError):
                replace(profile, **{field: value})
    with pytest.raises(ValueError):
        replace(profile, peak_current_ma=200)


def test_peak_is_immediate_even_during_startup_and_with_negative_current(profile):
    detector = LoadDetector(profile)
    detector.set_goal(1, 0)
    assert detector.update(0, -650, 0) == 'peak_current'


def test_brief_startup_spike_does_not_trigger_sustained_or_trend(profile):
    detector = LoadDetector(profile)
    detector.set_goal(1, 0)
    assert detector.update(0, 50, 0) is None
    assert detector.update(0, 400, 0.02) is None
    assert detector.update(0.2, 50, 0.05) is None
    assert detector.update(0.4, 50, 0.2) is None


def test_sustained_current_does_not_require_a_motion_command(profile):
    detector = LoadDetector(profile)
    assert detector.update(0, 350, 0) is None
    assert detector.update(0, 350, 0.21) == 'sustained_current'


def test_rising_load_uses_filtered_rate_and_startup_is_not_reset_by_streaming(profile):
    detector = LoadDetector(replace(profile, sustained_current_ma=500))
    detector.update(0, 50, 0)
    detector.set_goal(1, 0)
    for stamp, current in [(0.11, 150), (0.16, 200)]:
        detector.set_goal(1 + stamp, stamp)
        assert detector.update(stamp, current, stamp) is None
    detector.set_goal(2, 0.22)
    assert detector.update(0.22, 260, 0.22) == 'rising_load'


def test_stall_requires_load_position_error_and_lack_of_motion(profile):
    detector = LoadDetector(profile)
    detector.update(0, 200, 0)
    detector.set_goal(1, 0)
    assert detector.update(0, 200, 0.11) is None
    assert detector.update(0, 200, 0.32) == 'stalled_under_load'
    holding = LoadDetector(profile)
    holding.update(0, 200, 0)
    holding.set_goal(0, 0)
    assert holding.update(0, 200, 0.4) is None
    moving = LoadDetector(profile)
    moving.update(0, 200, 0)
    moving.set_goal(1, 0)
    assert moving.update(0.1, 200, 0.11) is None
    assert moving.update(0.3, 200, 0.32) is None


def test_invalid_and_stale_feedback_is_not_reused_as_a_normal_sample(profile):
    detector = LoadDetector(profile)
    detector.update(0, 50, 0)
    assert detector.update(0, 50, 2) == 'feedback_timeout'
    assert detector.sample.timestamp == 0
    assert detector.update(0, float('nan'), 0.1) == 'invalid_feedback'
    assert detector.update(0, 50, 0) == 'invalid_feedback_time'


def arm_fake_bus(client, profile, monkeypatch):
    # Keep detector timestamps deterministic: exercise the poll path explicitly.
    monkeypatch.setattr(threading.Thread, 'start', lambda self: None)
    client.packet_handler.readTxRx = Mock(return_value=([0] * 15, 0, 0))
    client.enable_load_protection({mid: profile for mid in client.motor_ids})
    client._load_thread = None


def test_trip_disables_only_affected_motor_and_blocks_future_motion(bus, profile, monkeypatch):
    client, packets = bus
    arm_fake_bus(client, profile, monkeypatch)
    data = [0] * 15
    data[13] = 100  # 650 mA, above synthetic peak threshold
    client.packet_handler.readTxRx.side_effect = [(data, 0, 0), ([0] * 15, 0, 0)]
    client.read_position_velocity_current()
    assert client.load_faults[2].reason == 'peak_current'
    assert client.load_faults[2].torque_off_acknowledged
    client.packet_handler.write1ByteTxRx.assert_called_once_with(2, 40, 0)
    assert 3 not in client.load_faults
    for operation in [lambda: client.write_desired_pos([2], [1]),
                      lambda: client.write_profile_velocity([2], [100]),
                      lambda: client.write_torque_limit([2], [100]),
                      lambda: client.set_torque_enabled([2], True)]:
        with pytest.raises(MotorError, match='latched'):
            operation()
    assert not packets
    client.write_desired_pos([3], [1])
    assert len(packets) == 1
    client.packet_handler.readTxRx.side_effect = None
    client.read_position_velocity_current()
    assert 2 in client.load_faults  # low current never automatically resets


def test_failed_torque_off_remains_latched_and_retries(bus, profile, monkeypatch):
    client, _ = bus
    arm_fake_bus(client, profile, monkeypatch)
    client.packet_handler.write1ByteTxRx.return_value = (-1, 0)
    client._latch_load_fault(2, 'peak_current', monotonic())
    client._enforce_load_faults()
    assert not client.load_faults[2].torque_off_acknowledged
    client.packet_handler.write1ByteTxRx.return_value = (0, 0)
    client._poll_load_protection()
    assert client.load_faults[2].torque_off_acknowledged


def test_stale_feedback_blocks_commands_even_if_worker_has_not_run(bus, profile, monkeypatch):
    client, packets = bus
    arm_fake_bus(client, profile, monkeypatch)
    detector = client._load_detectors[2]
    detector.sample = replace(detector.sample, timestamp=monotonic() - 2)
    with pytest.raises(MotorError, match='feedback_timeout'):
        client.write_desired_pos([2], [1])
    assert not packets
    assert client.load_faults[2].torque_off_acknowledged


def test_missing_feedback_and_transport_exception_fail_closed(bus, profile, monkeypatch):
    client, _ = bus
    arm_fake_bus(client, profile, monkeypatch)
    for detector in client._load_detectors.values():
        detector.sample = replace(detector.sample, timestamp=monotonic() - 2)
    client.packet_handler.readTxRx.return_value = ([], -1, 0)
    client._poll_load_protection()
    assert all(f.reason == 'feedback_timeout' for f in client.load_faults.values())
    assert all(f.torque_off_acknowledged for f in client.load_faults.values())


def test_protection_cannot_be_reconfigured_or_enabled_with_torque_on(bus, profile, monkeypatch):
    client, _ = bus
    client.packet_handler.read1ByteTxRx.return_value = (1, 0, 0)
    with pytest.raises(MotorError, match='Disable every motor'):
        client.enable_load_protection({2: profile, 3: profile})
    assert not client._load_detectors
    client.packet_handler.read1ByteTxRx.return_value = (0, 0, 0)
    arm_fake_bus(client, profile, monkeypatch)
    with pytest.raises(MotorError, match='cannot be replaced'):
        client.enable_load_protection({2: profile, 3: profile})


def test_background_sampling_trips_without_any_external_reads(profile):
    client = create_mock_motor_client('sts3215', [2], 'mock', 1_000_000)
    client.connect()
    try:
        client.enable_load_protection({2: profile}, poll_interval_s=0.005)
        client.set_torque_enabled([2], True)
        with client._bus_lock:
            client._cur[2] = 650
        deadline = time.monotonic() + 2
        while not client.load_faults and time.monotonic() < deadline:
            time.sleep(0.005)
        assert client.load_faults[2].reason == 'peak_current'
        assert not client._torque_enabled[2]
        with pytest.raises(MotorError):
            client.set_torque_enabled([2], True)
    finally:
        client.disconnect()
    assert not client._load_thread.is_alive()
    with pytest.raises(MotorError, match='new client'):
        client.connect()
