import json
import math
from pathlib import Path
import threading
import time
from types import SimpleNamespace

import numpy as np
import pytest

from orca_core.hardware.motor_factory import create_mock_motor_client
from orca_core.utils.timing import monotonic
from orca_core.vision.follow import FollowBridge, FollowWorker
from orca_core.vision.tracking import Frame, bend, joint_angles, load_settings, map_angles, select_hand


@pytest.fixture
def settings():
    value = load_settings(Path(__file__).resolve().parents[1] / 'vision_teleop.json')
    value['joint_mapping'] = {'index_mcp': value['joint_mapping']['index_mcp']}
    value['hardware'] = {
        'confirmed': True,
        'position_limits_counts': {'2': [800, 3000]},
        'load_protection': {'2': dict(warning_current_ma=100, sustained_current_ma=300,
                                    peak_current_ma=600, rise_rate_ma_s=400,
                                    stall_current_ma=150, stall_motion_rad=0.01,
                                    position_error_rad=0.02)},
        'torque_limit_raw': 200,
        'position_speed_counts_s': 100,
    }
    return value


def frame(target=80, sequence=1, stamp=None):
    return Frame(sequence, monotonic() if stamp is None else stamp, None,
                 {'index_mcp': target}, 'Right', 0.99, 'test')


class TestHand:
    __test__ = False

    def __init__(self):
        self.motor_client = create_mock_motor_client('sts3215', [2], 'mock', 1_000_000)
        self.motor_client.connect()
        self.motor_client._pos[2] = 2000 * 2 * math.pi / 4096
        self.config = SimpleNamespace(joint_to_motor_map={'index_mcp': 2})
        self.effective_joint_roms_dict = {'index_mcp': [10, 60]}
        self.events = []
        self.commands = []
        self.calibrated = True
        self.disabled = threading.Event()

    def is_connected(self):
        return self.motor_client.is_connected

    def is_calibrated(self):
        return self.calibrated

    def get_joint_position(self):
        return SimpleNamespace(as_dict=lambda: {'index_mcp': 20.0})

    def set_control_mode(self, mode, ids):
        assert mode == 'position'
        self.motor_client.set_operating_mode(ids, 3)

    def enable_torque(self, ids):
        self.events.append('enable')
        self.disabled.clear()
        return self.motor_client.set_torque_enabled(ids, True)

    def disable_torque(self, ids):
        self.events.append('disable')
        self.disabled.set()
        return self.motor_client.set_torque_enabled(ids, False)

    def set_joint_positions(self, positions):
        self.commands.append(dict(positions))
        self.motor_client.write_desired_pos([2], [(2000 + positions['index_mcp'] * 2) * 2 * math.pi / 4096])


@pytest.fixture
def hand():
    value = TestHand()
    yield value
    value.motor_client.disconnect()


def test_geometry_and_invalid_landmarks():
    assert bend(np.array([0, 0, 0]), np.array([0, 1, 0]), np.array([0, 2, 0])) == 0
    assert bend(np.array([0, 0, 0]), np.array([0, 1, 0]), np.array([0, 1, 1])) == 90
    for invalid in (np.zeros((21, 3)), np.full((21, 3), np.nan), np.zeros((20, 3))):
        with pytest.raises(ValueError):
            joint_angles(invalid)


def test_mapping_clamps_and_can_reverse(settings):
    assert map_angles({'index_mcp': 1000}, settings)['index_mcp'] == 85
    settings['joint_mapping']['index_mcp'].update(gain=-1, offset_deg=80)
    assert map_angles({'index_mcp': 20}, settings)['index_mcp'] == 60
    with pytest.raises(ValueError):
        map_angles({'index_mcp': float('nan')}, settings)


def test_hand_selection_never_switches_to_wrong_or_ambiguous_hand():
    right = [SimpleNamespace(category_name='Right', score=0.9)]
    left = [SimpleNamespace(category_name='Left', score=0.99)]
    result = SimpleNamespace(handedness=[left, right])
    assert select_hand(result, 'Right', 0.7) == (1, 0.9)
    assert select_hand(result, 'Right', 0.95) is None
    result.handedness = [right, right]
    assert select_hand(result, 'Right', 0.7) is None


@pytest.mark.parametrize('missing', ['confirmation', 'calibration', 'limits', 'current_profile', 'speed'])
def test_unready_hardware_never_enables_torque(hand, settings, missing):
    if missing == 'confirmation':
        settings['hardware']['confirmed'] = False
    elif missing == 'calibration':
        hand.calibrated = False
    elif missing == 'limits':
        settings['hardware']['position_limits_counts'] = {}
    elif missing == 'current_profile':
        settings['hardware']['load_protection'] = {}
    else:
        settings['hardware']['position_speed_counts_s'] = 0
    with pytest.raises(ValueError):
        FollowBridge(settings).arm(hand, frame())
    assert not hand.events
    assert not hand.commands


def test_arm_seeds_current_pose_and_follow_obeys_speed_and_rom(hand, settings):
    bridge = FollowBridge(settings)
    bridge.arm(hand, frame())
    assert bridge.targets == {'index_mcp': 20}
    assert hand.commands == []
    assert hand.events == ['disable', 'enable']
    now = bridge.last_time + 0.05
    bridge.step(frame(1000, stamp=now), now=now)
    assert 20 < hand.commands[-1]['index_mcp'] <= 20 + settings['max_joint_speed_deg_s'] / settings['command_hz'] + .00001
    previous_count = len(hand.commands)
    bridge.step(frame(1000, stamp=now), now=now + 0.01)
    assert len(hand.commands) == previous_count
    # A long processing pause cannot increase the permitted step size.
    now += 10
    bridge.step(frame(1000, sequence=2, stamp=now), now=now)
    assert hand.commands[-1]['index_mcp'] <= 20 + 2 * settings['max_joint_speed_deg_s'] / settings['command_hz'] + .00001
    bridge.stop()
    assert not hand.motor_client._torque_enabled[2]


@pytest.mark.parametrize('bad_frame', [None, Frame(2, 0, None, None, 'Right', 0, 'lost'),
                                      Frame(2, 0, None, {'index_mcp': 20}, 'Right', 0.99, 'old')])
def test_missing_or_stale_frame_never_sends_command(hand, settings, bad_frame):
    bridge = FollowBridge(settings)
    bridge.arm(hand, frame())
    with pytest.raises(ValueError):
        bridge.step(bad_frame)
    assert not hand.commands
    bridge.stop()


def test_existing_fault_stays_latched_and_denies_rearm(hand, settings):
    bridge = FollowBridge(settings)
    bridge.arm(hand, frame())
    hand.motor_client._latch_load_fault(2, 'peak_current', monotonic())
    with pytest.raises(ValueError, match='protection locked'):
        bridge.step(frame())
    bridge.stop()
    with pytest.raises(ValueError, match='protection is locked'):
        bridge.arm(hand, frame())
    assert not hand.motor_client._torque_enabled[2]
    assert hand.motor_client.load_faults


def test_watchdog_disarms_even_when_camera_produces_no_more_frames(hand, settings):
    sample = frame()
    tracker = SimpleNamespace(snapshot=lambda: (sample, 'test'))
    worker = FollowWorker(tracker, settings)
    try:
        worker.arm(hand)
        deadline = monotonic() + 2
        while 'enable' not in hand.events and monotonic() < deadline:
            time.sleep(0.01)
        assert 'enable' in hand.events
        assert hand.disabled.wait(2)
        assert not worker.bridge.active
        assert not hand.motor_client._torque_enabled[2]
        time.sleep(0.1)
        assert hand.events.count('enable') == 1
    finally:
        worker.close()
