import json
import threading
from unittest.mock import Mock

import pytest

from orca_core.connect_recovery import recover_on_connect
from orca_core.hardware.sts3215_client import RAD_PER_COUNT
from orca_core.legacy_control import LegacyJogWorker, LegacyLimits
from orca_core.legacy_motion import LegacyBus, MAX_MOTOR_SPEED
from orca_core.motion_speed import load_action_speed, save_action_speed
from orca_core.motor_poses import midpoint_motors, read_poses, save_pose
from tests.legacy_serial_fixture import SerialServo, attach_serial
from tests.test_commissioning import hand, recorded_settings
from tests.test_launcher import launcher
from tests.test_legacy_control import wait
from tests.test_legacy_vision import frame, make_bridge
from tests.test_limit_debug import settings_path


def test_shared_speed_setting_defaults_and_keeps_bounds(tmp_path):
    desktop = tmp_path / 'servo_debug.json'
    assert load_action_speed(desktop) == 180
    desktop.with_name('motion_speed.json').write_text('{"speed_counts_s":350}', encoding='utf-8')
    assert load_action_speed(desktop) == 350
    desktop.with_name('motion_speed.local.json').write_text('{"percent":120}', encoding='utf-8')
    assert load_action_speed(desktop) == 216
    save_action_speed(desktop, 360)
    assert load_action_speed(desktop.with_name('vision_teleop.json')) == 360
    with pytest.raises(ValueError):
        save_action_speed(desktop, MAX_MOTOR_SPEED + 1)
    assert load_action_speed(desktop) == 360


def test_speed_register_preserves_direction_above_300():
    serial = SerialServo()
    bus = LegacyBus(serial)
    bus.sync_speed([2], -360)
    assert serial.registers[2][46] == (0x8000 | 360)
    with pytest.raises(ValueError):
        bus.sync_speed([2], MAX_MOTOR_SPEED + 1)
    assert serial.registers[2][46] == (0x8000 | 360)


def test_desktop_applies_shared_speed_without_connecting(launcher):
    launcher.action_speed.set('220')
    launcher.apply_action_speed()
    assert load_action_speed(launcher.settings_path) == 220
    launcher.controller.factory.assert_not_called()


def test_jog_uses_shared_speed_and_leaves_short_step_at_60(hand, recorded_settings):
    serial = attach_serial(hand)
    limits = LegacyLimits(hand, recorded_settings)
    start, span = limits.arc_for(2, limits.directions)
    hand.motor_client._pos[2] = ((start + span // 2) % 4096) * RAD_PER_COUNT
    save_action_speed(recorded_settings, 360)
    worker = LegacyJogWorker(hand, recorded_settings, ['index_pip'], 1)
    try:
        wait(worker, lambda: worker.snapshot()[1])
        assert any(mid == 2 and address == 46 and value == 60 for mid, address, value in serial.writes)
        assert worker.hold(1, 120)
        wait(worker, lambda: serial.registers[2][46] == 360)
    finally:
        worker.close()


@pytest.mark.parametrize(('distance', 'first_speed'), [(180, 360), (60, 60)])
def test_pose_uses_shared_speed_but_keeps_approach_and_saved_data(hand, recorded_settings, distance, first_speed):
    serial = attach_serial(hand)
    motor = midpoint_motors(hand, recorded_settings)['2']
    motor['position_counts'] += 100
    position = motor['position_counts']
    hand.motor_client._pos[2] = (position - distance) * RAD_PER_COUNT
    key = save_pose(hand, recorded_settings, None, 'Scaled', {'2': motor})
    save_action_speed(recorded_settings, 360)
    cancelled = threading.Event()
    cancelled.wait = lambda _timeout: False
    recover_on_connect(hand, recorded_settings, cancelled, Mock(), pose_id=key)
    writes = [value & 32767 for mid, address, value in serial.writes if mid == 2 and address == 46 and value]
    assert writes[0] == first_speed
    assert 60 in writes
    assert read_poses(hand)['poses'][key]['motors']['2']['speed_counts_s'] == 180


def test_follow_reads_shared_speed_on_arm(hand, recorded_settings):
    config = json.loads(recorded_settings.read_text(encoding='utf-8'))
    config.update(motor_speed_counts_s=320, thumb_motor_speed_counts_s=270)
    recorded_settings.write_text(json.dumps(config), encoding='utf-8')
    bridge, settings, serial = make_bridge(hand, recorded_settings)
    save_action_speed(recorded_settings, 384)
    try:
        bridge.arm(hand, frame(settings))
        assert bridge.motor_speed == 384
        save_action_speed(recorded_settings, 220)
        assert bridge.motor_speed == 384
        assert not serial.writes
    finally:
        bridge.stop()
