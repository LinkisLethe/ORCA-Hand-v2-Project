"""In-memory first-calibration workflow using the real hand-to-STS mapping.

The endpoint positions and protection thresholds here are synthetic test data.
No physical serial port is opened and no calibration file is persisted.
"""
from dataclasses import replace
from pathlib import Path
from unittest.mock import Mock

import pytest

from orca_core import MockOrcaHand
from orca_core.calibration import CalibrationResult
from orca_core.hand_config import OrcaHandConfig
from orca_core.hardware.mock_sts3215_client import MockSTS3215Client
from orca_core.hardware.sts3215_client import RAD_PER_COUNT
from orca_core.joint_jog import JogBridge
from orca_core.vision.tracking import load_settings


@pytest.mark.parametrize('joint', ['index_mcp', 'wrist'])
def test_manual_calibration_to_joint_jog_uses_real_sts_mapping(tmp_path, monkeypatch, joint):
    calibration_path = tmp_path / 'calibration.yaml'
    config = replace(
        OrcaHandConfig.from_config_path(model_name='orcahand-right'),
        calibration_path=str(calibration_path), motor_type='sts3215',
        control_mode='position', max_current='default',
        calibration_current='default', wrist_calibration_current='default',
    )
    persist = Mock(side_effect=AssertionError('This workflow must remain in memory'))
    monkeypatch.setattr('orca_core.maintenance.calibration_routine.persist_calibration', persist)
    hand = MockOrcaHand(config=config)
    bridge = None
    try:
        success, message = hand.connect()
        assert success, message
        client = hand.motor_client
        assert isinstance(client, MockSTS3215Client)
        # Mock connect seeds ready-to-use calibration; model a new hand instead.
        hand.calibration = CalibrationResult.empty(config.motor_ids)
        assert not hand.is_calibrated()

        torque_calls = []
        set_torque = client.set_torque_enabled

        def track_torque(ids, enabled, *args, **kwargs):
            torque_calls.append((tuple(ids), enabled))
            return set_torque(ids, enabled, *args, **kwargs)

        monkeypatch.setattr(client, 'set_torque_enabled', track_torque)
        captures = []

        def place_joint_at_endpoint(request):
            assert not any(client._torque_enabled.values())
            sign = 1 if request['direction'] == 'flex' else -1
            if hand.config.joint_inversion_dict.get(request['joint'], False):
                sign = -sign
            # Simulate the operator moving the limp mechanism, without a command.
            client._pos[request['motor']] = (3000 if sign > 0 else 1000) * RAD_PER_COUNT
            captures.append((request['joint'], request['direction']))
            return 'record'

        hand.calibrate(manual=True, prompt_callback=place_joint_at_endpoint,
                       persist=False, force_wrist=True)

        assert set(captures) == {(joint, direction) for joint in config.joint_ids
                                 for direction in ('flex', 'extend')}
        assert all(not enabled for _, enabled in torque_calls)
        assert not any(client._torque_enabled.values())
        assert hand.is_calibrated()
        for limits in hand.calibration.motor_limits_dict.values():
            assert limits == pytest.approx([1000 * RAD_PER_COUNT, 3000 * RAD_PER_COUNT])
        persist.assert_not_called()
        assert not calibration_path.exists()

        # Put all motors inside the test-only soft limits before enabling one joint.
        for mid in client.motor_ids:
            client._pos[mid] = 2000 * RAD_PER_COUNT
        settings = load_settings(Path(__file__).resolve().parents[1] / 'vision_teleop.json')
        settings['hardware'] = {
            'confirmed': True,
            'position_limits_counts': {str(mid): [1100, 2900] for mid in client.motor_ids},
            'load_protection': {
                str(mid): dict(warning_current_ma=100, sustained_current_ma=300,
                               peak_current_ma=600, rise_rate_ma_s=400,
                               stall_current_ma=150, stall_motion_rad=0.01,
                               position_error_rad=0.02)
                for mid in client.motor_ids
            },
            'torque_limit_raw': 200,
            'position_speed_counts_s': 100,
        }
        settings['manual_wrist'] = {'confirmed': True, 'joint_limits_deg': [-60, 60]}
        motor = config.joint_to_motor_map[joint]
        before = hand.get_joint_position().as_dict()[joint]
        motor_before = dict(client._pos)
        bridge = JogBridge(settings)
        bridge.arm_joints(hand, [joint])
        assert {mid for mid, enabled in client._torque_enabled.items() if enabled} == {motor}
        assert client._pos == pytest.approx(motor_before)

        bridge.move(1)
        assert hand.get_joint_position().as_dict()[joint] == pytest.approx(before + 1, abs=0.05)
        assert client._pos[motor] != motor_before[motor]
        assert all(client._pos[mid] == pytest.approx(value)
                   for mid, value in motor_before.items() if mid != motor)

        bridge.stop()
        assert not any(client._torque_enabled.values())
        assert not bridge.active
        persist.assert_not_called()
        assert not calibration_path.exists()
    finally:
        if bridge is not None:
            bridge.stop()
        hand.disconnect()
