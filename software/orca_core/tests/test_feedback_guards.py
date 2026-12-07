"""Reject faulty or stale feedback before arming and recording limits."""
from unittest.mock import Mock

import numpy as np
import pytest

from orca_core.joint_jog import JogBridge
from orca_core.limit_debug import DebugSampler, LimitDebugSession
from orca_core.vision.follow import FollowBridge
from tests.test_limit_debug import settings_path
from tests.test_sts3215_client import bus
from tests.test_vision import hand, settings, frame


def test_hardware_error_invalidates_feedback_and_blocks_marking(bus, settings_path):
    client, _ = bus
    data = [0] * 15
    data[:2] = [0, 8]
    client.packet_handler.readTxRx = Mock(return_value=(data, 0, 4))
    session = LimitDebugSession(settings_path, client.motor_ids)
    sampler = DebugSampler(client, session)
    sampler.sample_once()
    assert not client.last_read_ok
    assert session.error
    assert not session.latest()
    with pytest.raises(ValueError, match='fresh feedback'):
        session.mark_limit(2, 'Outward')
    client.packet_handler.readTxRx.return_value = (data, 0, 0)
    sampler.sample_once()
    assert client.last_read_ok
    assert session.error is None
    assert session.latest()


def test_faulted_byte_read_does_not_report_done_or_valid_temperature(bus):
    client, _ = bus
    client.packet_handler.read1ByteTxRx.return_value = (0, 0, 4)
    assert not client.read_status_is_done_moving()
    assert np.isnan(client.read_temperature()).all()


@pytest.mark.parametrize('manual', [False, True])
def test_stale_joint_read_is_not_hidden_by_a_later_success(hand, settings, monkeypatch, manual):
    valid = {'value': False}
    client = hand.motor_client
    monkeypatch.setattr(type(client), 'last_read_ok', property(lambda _: valid['value']))
    original = client.read_position_velocity_current
    def successful_later_read():
        valid['value'] = True
        return original()
    read = Mock(side_effect=successful_later_read)
    monkeypatch.setattr(client, 'read_position_velocity_current', read)
    bridge = JogBridge(settings) if manual else FollowBridge(settings)
    with pytest.raises(ValueError, match='Invalid joint feedback'):
        if manual:
            bridge.arm_joints(hand, ['index_mcp'])
        else:
            bridge.arm(hand, frame())
    read.assert_not_called()
    assert not hand.events
    assert not client._torque_enabled[2]
