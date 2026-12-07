import time
import math
from types import SimpleNamespace

import pytest

from orca_core.joint_jog import JogBridge, JogWorker
from orca_core.hardware.motor_factory import create_mock_motor_client
from orca_core.utils.timing import monotonic
from tests.test_vision import hand, settings


def wait_until(predicate, timeout=2):
    deadline = monotonic() + timeout
    while monotonic() < deadline:
        if predicate():
            return
        time.sleep(0.01)
    assert predicate()


@pytest.mark.parametrize('missing', ['calibration', 'confirmation', 'limits', 'profiles'])
def test_manual_motion_requires_calibration_and_protection(hand, settings, missing):
    if missing == 'calibration':
        hand.calibrated = False
    elif missing == 'confirmation':
        settings['hardware']['confirmed'] = False
    elif missing == 'limits':
        settings['hardware']['position_limits_counts'] = {}
    else:
        settings['hardware']['load_protection'] = {}
    with pytest.raises(ValueError):
        JogBridge(settings).arm_joints(hand, ['index_mcp'])
    assert hand.events == []


def test_manual_arm_holds_current_pose_and_clamps_joint_rom(hand, settings):
    bridge = JogBridge(settings)
    bridge.arm_joints(hand, ['index_mcp'])
    assert hand.commands == []
    assert bridge.targets == {'index_mcp': 20}
    bridge.move(1)
    assert hand.commands[-1] == {'index_mcp': 21}
    bridge.targets['index_mcp'] = 59.8
    bridge.move(1)
    assert hand.commands[-1] == {'index_mcp': 60}
    with pytest.raises(ValueError):
        bridge.move(2)
    bridge.hold()
    assert hand.commands[-1] == {'index_mcp': 20}
    bridge.stop()
    assert not hand.motor_client._torque_enabled[2]


def test_ui_heartbeat_loss_disarms_without_new_motion(hand, settings):
    worker = JogWorker(hand, settings, ['index_mcp'])
    try:
        wait_until(lambda: worker.snapshot()[1])
        assert hand.commands == []
        assert hand.disabled.wait(2)
        wait_until(lambda: not worker.engaged)
        assert 'timeout' in worker.snapshot()[0]
        assert hand.events.count('enable') == 1
    finally:
        worker.close()


def test_key_repeat_does_not_repeat_single_steps_and_release_holds(hand, settings):
    worker = JogWorker(hand, settings, ['index_mcp'])
    try:
        wait_until(lambda: worker.snapshot()[1])
        worker.press(1, 5)
        wait_until(lambda: len(hand.commands) == 1)
        for _ in range(5):
            worker.heartbeat()
            worker.press(1, 5)
            time.sleep(0.01)
        assert hand.commands == [{'index_mcp': 21}]
        deadline = monotonic() + 1
        while len(hand.commands) == 1 and monotonic() < deadline:
            worker.heartbeat()
            time.sleep(0.01)
        assert len(hand.commands) >= 2
        assert hand.commands[-1]['index_mcp'] > 21
        worker.release()
        wait_until(lambda: hand.commands[-1] == {'index_mcp': 20})
        assert hand.commands[-1] == {'index_mcp': 20}
    finally:
        worker.close()
    assert not hand.motor_client._torque_enabled[2]


def test_latched_fault_blocks_manual_reenable(hand, settings):
    bridge = JogBridge(settings)
    bridge.arm_joints(hand, ['index_mcp'])
    hand.motor_client._latch_load_fault(2, 'peak_current', monotonic())
    with pytest.raises(ValueError, match='locked'):
        bridge.move(1)
    assert not hand.commands
    bridge.stop()
    with pytest.raises(ValueError, match='locked'):
        bridge.arm_joints(hand, ['index_mcp'])
    assert not hand.motor_client._torque_enabled[2]


def test_multi_joint_commands_follow_config_mapping_and_individual_roms(hand, settings):
    hand.motor_client.disconnect()
    hand.motor_client = create_mock_motor_client('sts3215', [2, 9], 'mock', 1_000_000)
    hand.motor_client.connect()
    for mid in [2, 9]:
        hand.motor_client._pos[mid] = 2000 * 2 * math.pi / 4096
    hand.config.joint_to_motor_map = {'index_mcp': 9, 'middle_pip': 2}
    hand.effective_joint_roms_dict = {'index_mcp': [10, 20.5], 'middle_pip': [0, 60]}
    hand.get_joint_position = lambda: SimpleNamespace(as_dict=lambda: {'index_mcp': 20, 'middle_pip': 30})
    hand.set_joint_positions = lambda positions: hand.commands.append(dict(positions))
    hardware = settings['hardware']
    hardware['position_limits_counts']['9'] = list(hardware['position_limits_counts']['2'])
    hardware['load_protection']['9'] = dict(hardware['load_protection']['2'])
    bridge = JogBridge(settings)
    bridge.arm_joints(hand, ['index_mcp', 'middle_pip'])
    assert bridge.motor_ids == [9, 2]
    bridge.move(1)
    assert hand.commands[-1] == {'index_mcp': 20.5, 'middle_pip': 31}
    bridge.stop()
    assert all(not hand.motor_client._torque_enabled[mid] for mid in [2, 9])
