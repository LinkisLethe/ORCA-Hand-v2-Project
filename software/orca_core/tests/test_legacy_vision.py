"""Vision-to-legacy integration with register-level serial, never real hardware."""
import json
import math
import time
from dataclasses import replace
from types import SimpleNamespace
from unittest.mock import Mock

import pytest

from tests.test_commissioning import hand, recorded_settings
from tests.legacy_serial_fixture import attach_serial
from orca_core.commissioning import recorded_endpoints, limit_store_path
from orca_core.hardware.sts3215_client import RAD_PER_COUNT
from orca_core.manual_limits import confirm_direction, direction_path
from orca_core.motion_speed import save_action_speed
from orca_core.utils.timing import monotonic
from orca_core.vision.axis_calibration import save_sample
from orca_core.vision.demonstration import context, make_record, signature
from orca_core.vision.legacy_follow import (
    EndpointMapping, LegacyFollowBridge, LegacyFollowWorker, VisualCommandBus, build_mappings, mapping_path,
)
from orca_core.legacy_motion import ACCELERATION, LOCK, MODE, TORQUE
from orca_core.vision.tracking import Frame, load_settings
from orca_core.vision.upstream import FINGER_JOINTS, PacketDecoder


def settings_for(path):
    settings = load_settings(path)
    settings['source'] = 'upstream'
    settings['joint_mapping'] = {joint: dict(gain=1, offset_deg=0, min_deg=-180, max_deg=180)
                                 for joint in sorted(FINGER_JOINTS)}
    return settings


def frame(settings, values=None, sequence=1, stamp=None):
    targets = dict.fromkeys(settings['joint_mapping'], 0.0)
    targets.update(values or {})
    return Frame(sequence, monotonic() if stamp is None else stamp, None, targets, 'Right', .99, 'test')


def select_only(hand, path, joints):
    direction_path(hand).write_text('{}')
    for joint in joints:
        points = recorded_endpoints(hand, joint, path)
        confirm_direction(hand, hand.config.joint_to_motor_map[joint], points, points['upper']['direction'])


def make_bridge(hand, path, joints=('index_pip',)):
    serial = attach_serial(hand)
    select_only(hand, path, joints)
    settings = settings_for(path)
    bridge = LegacyFollowBridge(settings, path)
    return bridge, settings, serial


@pytest.mark.parametrize('positive', [True, False])
def test_normalized_mapping_clamps_both_ends_and_wraps_without_shortcut(positive):
    mapping = EndpointMapping(2, 3500, 2500, -15, 107, positive)
    assert mapping.offset(-1000) == (20 if positive else 2480)
    assert mapping.offset(1000) == (2480 if positive else 20)
    assert mapping.offset(46) == 1250
    assert mapping.angle((3500 + 1250) % 4096) == pytest.approx(46)


def thumb_landmarks(angle):
    points = [(0.0, 0.0, 0.0)] * 21
    points[3] = (1.0, 0.0, 0.0)
    points[4] = (1 + math.cos(math.radians(angle)), math.sin(math.radians(angle)), 0.0)
    return tuple(points)


@pytest.mark.parametrize('demo_enabled', [False, True])
def test_thumb_tip_straight_target_retracts_from_backbend_and_keeps_inward_direction(hand, recorded_settings,
                                                                                        demo_enabled):
    bridge, settings, serial = make_bridge(hand, recorded_settings, ('thumb_dip',))
    recorded_settings.with_name('vision_demonstrations.json').write_text(
        json.dumps({'version': 1, 'enabled': demo_enabled, 'poses': []}), encoding='utf-8',
    )
    limits, _, _ = build_mappings(hand, settings, recorded_settings)
    sig = signature(limits, 16)
    straight = sig['span'] // 2
    settings['thumb_tip_straight'] = dict(position_counts=(sig['start'] + straight) % 4096, calibration=sig)
    _, mappings, skipped = build_mappings(hand, settings, recorded_settings)
    mapping = mappings['thumb_dip']
    assert 'thumb_dip' not in skipped
    assert mapping.offset(-2.5) == mapping.offset(0) == straight
    assert mapping.offset(30) < straight
    hand.motor_client._pos[16] = ((sig['start'] + straight + 100) % 4096) * RAD_PER_COUNT
    sample = replace(frame(settings, {'thumb_dip': -2.5}), world_landmarks=thumb_landmarks(0))
    try:
        bridge.arm(hand, sample)
        bridge.step(sample)
        assert bridge.feedback['thumb_dip']['target_counts'] == (sig['start'] + straight) % 4096
        assert serial.registers[16][46] & 32768
    finally:
        bridge.stop()


def test_thumb_tip_follows_bone_bend_and_holds_if_landmarks_are_missing(hand, recorded_settings):
    bridge, settings, serial = make_bridge(hand, recorded_settings, ('thumb_dip',))
    limits, _, _ = build_mappings(hand, settings, recorded_settings)
    sig = signature(limits, 16)
    straight = (sig['start'] + sig['span'] // 2) % 4096
    settings['thumb_tip_straight'] = dict(position_counts=straight, calibration=sig)
    hand.motor_client._pos[16] = straight * RAD_PER_COUNT
    bent = replace(frame(settings, {'thumb_dip': -1.4}), world_landmarks=thumb_landmarks(30))
    try:
        bridge.arm(hand, bent)
        bridge.last_time = monotonic() - .1
        bridge.step(bent)
        feedback = bridge.feedback['thumb_dip']
        assert feedback['retarget_deg'] == -1.4
        assert feedback['accepted_deg'] == pytest.approx(30)
        assert feedback['target_counts'] < straight and serial.registers[16][46] & 32768

        missing = frame(settings, {'thumb_dip': 60}, sequence=2)
        bridge.step(missing)
        assert bridge.feedback['thumb_dip']['missing_tip']
        assert bridge.feedback['thumb_dip']['target_counts'] == bridge.feedback['thumb_dip']['position_counts']
        assert serial.registers[16][46] == 0
    finally:
        bridge.stop()


@pytest.mark.parametrize('visual_angle', [0.0, 9.5, 10.0])
def test_thumb_tip_returns_to_saved_straight_with_residual_visual_bend(hand, recorded_settings, visual_angle):
    bridge, settings, serial = make_bridge(hand, recorded_settings, ('thumb_dip',))
    limits, _, _ = build_mappings(hand, settings, recorded_settings)
    sig = signature(limits, 16)
    straight = (sig['start'] + sig['span'] // 2) % 4096
    settings['thumb_tip_straight'] = dict(position_counts=straight, calibration=sig)
    settings['thumb_tip_open_deg'] = 10.0
    hand.motor_client._pos[16] = ((straight - 50) % 4096) * RAD_PER_COUNT
    try:
        bridge.arm(hand, replace(frame(settings), world_landmarks=thumb_landmarks(30)))
        # A small final extension must clear the accepted bent angle even if
        # the change is smaller than the tip's one-degree noise deadband.
        bridge._accepted_thumb_angles['thumb_dip'] = 10.1
        for sequence in range(2, 6):
            now = monotonic()
            bridge.last_time = now - .1
            sample = replace(frame(settings, sequence=sequence, stamp=now),
                             world_landmarks=thumb_landmarks(visual_angle))
            bridge.step(sample, now=now)
        assert bridge.feedback['thumb_dip']['target_counts'] == straight
        assert bridge.feedback['thumb_dip']['accepted_deg'] == pytest.approx(visual_angle)
        assert any(mid == 16 and address == 46 and 0 < value < 32768 for mid, address, value in serial.writes)
        mapping = bridge.mappings['thumb_dip']
        # Full flexion is still available, and no angle commands past straight.
        assert mapping.offset(107) == limits.MARGIN
        assert mapping.offset(-10) == mapping.offset(0) == mapping.offset(10)
        assert mapping.offset(10.5) < mapping.offset(10)
    finally:
        bridge.stop()


@pytest.mark.parametrize('open_deg', [-1, 31, True, float('nan')])
def test_invalid_thumb_tip_straight_band_excludes_axis(hand, recorded_settings, open_deg):
    _, settings, _ = make_bridge(hand, recorded_settings, ('thumb_dip',))
    limits, _, _ = build_mappings(hand, settings, recorded_settings)
    sig = signature(limits, 16)
    settings['thumb_tip_straight'] = dict(position_counts=(sig['start'] + sig['span'] // 2) % 4096,
                                          calibration=sig)
    settings['thumb_tip_open_deg'] = open_deg
    _, mappings, skipped = build_mappings(hand, settings, recorded_settings)
    assert 'thumb_dip' not in mappings and 'tolerance' in skipped['thumb_dip']


def test_thumb_tip_completes_flexion_and_extension_with_encoder_feedback(hand, recorded_settings, monkeypatch):
    bridge, settings, serial = make_bridge(hand, recorded_settings, ('thumb_dip',))
    limits, _, _ = build_mappings(hand, settings, recorded_settings)
    sig = signature(limits, 16)
    straight = (sig['start'] + sig['span'] // 2) % 4096
    settings['thumb_tip_straight'] = dict(position_counts=straight, calibration=sig)
    settings['thumb_tip_open_deg'] = 10.0
    hand.motor_client._pos[16] = straight * RAD_PER_COUNT
    clock = [monotonic()]
    monkeypatch.setattr('orca_core.vision.legacy_follow.monotonic', lambda: clock[0])
    save_action_speed(recorded_settings, 350)
    try:
        bridge.arm(hand, frame(settings, stamp=clock[0]))
        sequence = 1
        for bend in (80, 5, 80, 5):
            desired = round(bridge.mappings['thumb_dip'].start + bridge.mappings['thumb_dip'].offset(bend)) % 4096
            for _ in range(300):
                sequence += 1
                clock[0] += .025
                sample = replace(frame(settings, sequence=sequence, stamp=clock[0]),
                                 world_landmarks=thumb_landmarks(bend))
                bridge.step(sample, now=clock[0])
                row = bridge.feedback['thumb_dip']
                if abs(row['position_counts'] - desired) <= bridge.deadband_counts:
                    break
            else:
                pytest.fail(f'Thumb did not reach {desired}: {row}')
        assert abs(bridge.feedback['thumb_dip']['position_counts'] - straight) <= 11
    finally:
        bridge.stop()


@pytest.mark.parametrize('has_open_reference', [False, True])
def test_thumb_middle_demos_work_without_full_hand_open_reference(hand, recorded_settings, has_open_reference):
    from orca_core.vision.demonstration import save_store

    _, settings, _ = make_bridge(hand, recorded_settings, ('thumb_mcp',))
    settings['thumb_follow_response'] = {'thumb_mcp': 2.0}
    limits, _, _ = build_mappings(hand, settings, recorded_settings)
    sig = signature(limits, 15)
    joint = 'thumb_mcp'
    profile = context(hand, settings, recorded_settings)
    rows = []
    for name, angle, fraction in (
        ('Naturally open' if has_open_reference else 'Thumb middle straight', 0, .75),
        ('Thumb middle flexed', 30, .25),
    ):
        pos = (sig['start'] + round(sig['span'] * fraction)) % 4096
        rows.append(make_record(name, {'angles': {joint: angle}}, {joint: pos}, {joint: sig}, profile))
    save_store(recorded_settings, {'version': 1, 'enabled': True, 'method': 'pose_learning_v2', 'poses': rows})
    _, mappings, skipped = build_mappings(hand, settings, recorded_settings)
    assert joint not in skipped
    assert not hasattr(mappings[joint], 'model')
    for row in rows:
        offset = mappings[joint].offset(row['visual']['angles'][joint])
        assert round(sig['start'] + offset) % 4096 == row['joints'][joint]['position']


def test_follow_reacquisition_only_skips_confirmed_registers():
    registers = {TORQUE: 0, MODE: 1, LOCK: 1, ACCELERATION: 30}
    device = Mock()
    device.read_byte.side_effect = lambda motor, address: registers[address]
    bus = VisualCommandBus(device, Mock())
    bus.set_mode(2, 1)
    bus.write_byte(2, ACCELERATION, 30)
    device.set_mode.assert_not_called()
    device.write_byte.assert_not_called()
    registers[LOCK] = 0
    bus.set_mode(2, 1)
    bus.write_byte(2, ACCELERATION, 40)
    device.set_mode.assert_called_once_with(2, 1)
    device.write_byte.assert_called_once_with(2, ACCELERATION, 40)


def test_build_mapping_uses_confirmed_labels_and_excludes_unknown_joints(hand, recorded_settings):
    select_only(hand, recorded_settings, ('index_pip', 'index_abd'))
    settings = settings_for(recorded_settings)
    _, mappings, skipped = build_mappings(hand, settings, recorded_settings)
    assert set(mappings) == {'index_pip'}
    assert not mappings['index_pip'].high_is_positive
    assert mappings['index_pip'].offset(107) == 20
    assert 'direction_at_max' in skipped['index_abd']
    assert 'Mark both' in skipped['middle_pip']
    mapping_path(recorded_settings).write_text(json.dumps({'index_abd': {'direction_at_max': 'Right'}}))
    _, mappings, _ = build_mappings(hand, settings, recorded_settings)
    assert mappings['index_abd'].high_is_positive
    limit_store_path(hand).write_text(json.dumps({'motors': {'2': {'pending_endpoints': {'upper': {}}}}}))
    _, mappings, skipped = build_mappings(hand, settings, recorded_settings)
    assert 'index_pip' not in mappings
    assert 'Mark both' in skipped['index_pip']


def test_spread_pair_enables_one_axis_with_calibrated_direction_and_rejects_stale_signature(hand, recorded_settings):
    _, settings, serial = make_bridge(hand, recorded_settings, ('index_abd', 'index_pip'))
    limits, _, _ = build_mappings(hand, settings, recorded_settings)
    joint = 'index_abd'
    motor = hand.config.joint_to_motor_map[joint]
    sig = signature(limits, motor)
    start, span = sig['start'], sig['span']
    profile = context(hand, settings, recorded_settings)
    for slot, degree, fraction in (('spread_open', 20, .25), ('spread_closed', 16.5, .75)):
        record = make_record(slot, {'angles': {joint: degree}}, {joint: (start + round(span * fraction)) % 4096},
                             {joint: sig}, profile)
        save_sample(recorded_settings, slot, record)
        _, mappings, skipped = build_mappings(hand, settings, recorded_settings)
        if slot == 'spread_open':
            assert joint not in mappings and 'other' in skipped[joint]
    assert not mappings[joint].high_is_positive
    assert mappings[joint].offset(20) == pytest.approx(round(span * .25))
    assert mappings[joint].offset(16.5) == pytest.approx(round(span * .75))
    record['visual']['angles'][joint] = 17.1
    save_sample(recorded_settings, 'spread_closed', record)
    _, mappings, skipped = build_mappings(hand, settings, recorded_settings)
    assert joint not in mappings and '2.9 degrees; at least 3' in skipped[joint]
    record['joints'][joint]['signature']['span'] += 1
    save_sample(recorded_settings, 'spread_closed', record)
    _, mappings, skipped = build_mappings(hand, settings, recorded_settings)
    assert joint not in mappings and 'Capture again' in skipped[joint]
    assert serial.writes == []


def test_arm_never_writes_or_requires_old_angle_calibration(hand, recorded_settings):
    bridge, settings, serial = make_bridge(hand, recorded_settings)
    hand.set_joint_positions = Mock(side_effect=AssertionError('Position backend must not be used'))
    hand.motor_client.prepare_manual_velocity = Mock(side_effect=AssertionError('New setup must not run'))
    assert not hand.is_calibrated()
    try:
        bridge.arm(hand, frame(settings))
        assert serial.writes == []
        assert bridge.motor_ids == [2]
        assert len(bridge.skipped) == 15
        bridge.targets['index_pip'] = 107
        bridge.step(frame(settings))
        assert serial.registers[2][46] & 32768  # Inward is the saved negative direction.
        assert not any(address in (42, 48) for _, address, _ in serial.writes)
        assert set(mid for mid, _, _ in serial.writes) == {2}
    finally:
        bridge.stop()
    assert serial.registers[2][40] == 0


def test_live_revision_ignores_display_changes_and_limits_outside_active_axes(hand, recorded_settings):
    bridge, settings, _ = make_bridge(hand, recorded_settings, ('index_pip', 'middle_pip'))
    select_only(hand, recorded_settings, ('index_pip',))
    try:
        bridge.arm(hand, frame(settings))
        original = bridge._record_stamp()
        config = json.loads(recorded_settings.read_text(encoding='utf-8'))
        config['show_retarget_preview'] = True
        config['hardware']['confirmed'] = not config['hardware'].get('confirmed', False)
        recorded_settings.write_text(json.dumps(config), encoding='utf-8')
        data = json.loads(direction_path(hand).read_text(encoding='utf-8'))
        data['9'] = {'positive_direction': 'Outward', 'endpoints': {'Inward': 20, 'Outward': 400}}
        direction_path(hand).write_text(json.dumps(data), encoding='utf-8')
        assert bridge._record_stamp() == original
        del data['2']
        direction_path(hand).write_text(json.dumps(data), encoding='utf-8')
        assert bridge._record_stamp() != original
    finally:
        bridge.stop()


def test_collision_configuration_blocks_arming_before_any_motor_write(hand, recorded_settings):
    bridge, settings, serial = make_bridge(hand, recorded_settings)
    recorded_settings.with_name('vision_collision.json').write_text(json.dumps({
        'enabled': True, 'hardware_match_verified': False}))
    with pytest.raises(ValueError, match='Collision'):
        bridge.arm(hand, frame(settings))
    assert not serial.writes
    assert bridge.hand is None


def test_collision_hold_stops_running_motors_before_feedback_check(hand, recorded_settings, monkeypatch):
    from orca_core.vision.collision_guard import CollisionGuard
    bridge, settings, serial = make_bridge(hand, recorded_settings)
    save_action_speed(recorded_settings, 90)
    _, maps, _ = build_mappings(hand, settings, recorded_settings)
    guard = Mock()
    guard.maps = maps
    guard.model.check.return_value = SimpleNamespace(safe=True)
    guard.message = 'Collision hold'
    def read_pose(bus):
        # The check must not run while a previous speed command is still active.
        assert serial.registers[2].get(46, 0) == 0
        positions = {j: bus.read_position(m.motor) for j, m in maps.items()}
        return positions, {j: m.angle(positions[j]) for j, m in maps.items()}
    guard.read_pose.side_effect = read_pose
    guard.decide.return_value = 30
    monkeypatch.setattr(CollisionGuard, 'create', Mock(return_value=guard))
    try:
        bridge.arm(hand, frame(settings))
        bridge.targets['index_pip'] = 107
        bridge.step(frame(settings))
        assert serial.registers[2][46] != 0
        assert serial.registers[2][46] & 32767 == 30
        guard.decide.return_value = 0
        bridge.step(frame(settings))
        assert serial.registers[2][46] == 0
        assert not bridge.feedback['index_pip']['moving']
        assert 'Collision hold' in bridge.status
    finally:
        bridge.stop()


def test_configured_camera_follow_speed_reaches_motor_and_retains_limit_stop(hand, recorded_settings):
    bridge, settings, serial = make_bridge(hand, recorded_settings)
    save_action_speed(recorded_settings, 90)
    try:
        bridge.arm(hand, frame(settings))
        assert not serial.writes
        bridge.targets['index_pip'] = 107
        bridge.step(frame(settings, {'index_pip': 107}))
        assert serial.registers[2][46] & 32767 == 90
        hand.motor_client._pos[2] = 1579 * RAD_PER_COUNT
        bridge.step(frame(settings, {'index_pip': 107}))
        assert serial.registers[2][46] == 0
        assert not bridge.feedback['index_pip']['moving']
        assert bridge.feedback['index_pip']['target_counts'] == 1579
    finally:
        bridge.stop()


def test_thumb_and_fingers_use_the_same_configured_speed(hand, recorded_settings):
    bridge, settings, serial = make_bridge(hand, recorded_settings, ('index_pip', 'thumb_mcp'))
    settings.update(motor_speed_counts_s=180, thumb_motor_speed_counts_s=270)
    save_action_speed(recorded_settings, 220)
    _, maps, _ = build_mappings(hand, settings, recorded_settings)
    for m in maps.values():
        hand.motor_client._pos[m.motor] = ((m.start + m.span // 2) % 4096) * RAD_PER_COUNT
    try:
        bridge.arm(hand, frame(settings))
        for j, m in maps.items():
            bridge.targets[j] = m.high_deg
        bridge.step(frame(settings))
        assert serial.registers[2][46] & 32767 == 220
        assert serial.registers[15][46] & 32767 == 220
    finally:
        bridge.stop()


@pytest.mark.parametrize('speed', [True, 0, 29, 32768, 90.5])
def test_invalid_follow_speed_is_rejected_before_writes(hand, recorded_settings, speed):
    bridge, settings, serial = make_bridge(hand, recorded_settings)
    recorded_settings.with_name('motion_speed.local.json').write_text(json.dumps({'speed_counts_s': speed}))
    with pytest.raises(ValueError, match='Action speed'):
        bridge.arm(hand, frame(settings))
    assert not serial.writes


def test_no_ready_joints_rejected_but_outside_arc_can_arm_without_writes(hand, recorded_settings):
    bridge, settings, serial = make_bridge(hand, recorded_settings, ())
    with pytest.raises(ValueError, match='No visual joints'):
        bridge.arm(hand, frame(settings))
    assert not serial.writes
    select_only(hand, recorded_settings, ('index_pip',))
    hand.motor_client._pos[2] = 4000 * RAD_PER_COUNT
    try:
        bridge.arm(hand, frame(settings))
        assert not serial.writes
        assert bridge.hand is hand
    finally:
        bridge.stop()


def test_limit_blocks_outward_command_while_other_motor_moves_and_allows_retreat(hand, recorded_settings):
    bridge, settings, serial = make_bridge(hand, recorded_settings, ('index_pip', 'index_mcp'))
    hand.motor_client._pos[2] = 1579 * RAD_PER_COUNT
    try:
        bridge.arm(hand, frame(settings))
        bridge.targets.update(index_pip=107, index_mcp=100)
        for _ in range(4):
            bridge.step(frame(settings, {'index_pip': 107, 'index_mcp': 100}))
        assert bridge.feedback['index_pip']['limit_direction'] == -1
        assert not any(mid == 2 and address == 46 and value for mid, address, value in serial.writes)
        assert serial.registers[3][46] > 0
        assert 'Limit reached: 2' in bridge.status
        bridge.targets['index_pip'] = -15
        bridge.step(frame(settings, {'index_pip': -15, 'index_mcp': 100}))
        assert 0 < serial.registers[2][46] < 32768
        assert bridge.feedback['index_pip']['limit_direction'] is None
    finally:
        bridge.stop()


def test_continuous_visual_command_stops_at_existing_margin(hand, recorded_settings):
    bridge, settings, serial = make_bridge(hand, recorded_settings)
    hand.motor_client._pos[2] = 1615 * RAD_PER_COUNT
    try:
        bridge.arm(hand, frame(settings))
        bridge.targets['index_pip'] = 107
        for _ in range(90):
            bridge.step(frame(settings, {'index_pip': 107}))
        position = hand.motor_client._pos[2] / RAD_PER_COUNT
        assert 1579 <= position and round(position) <= 1590
        assert serial.registers[2][46] == 0
        stationary = position
        for _ in range(5):
            bridge.step(frame(settings, {'index_pip': 107}))
        assert hand.motor_client._pos[2] / RAD_PER_COUNT == stationary
    finally:
        bridge.stop()


def test_cross_zero_tracking_uses_confirmed_arc_not_shortest_encoder_delta(hand, recorded_settings):
    bridge, settings, serial = make_bridge(hand, recorded_settings, ('middle_pip',))
    points = recorded_endpoints(hand, 'middle_pip', recorded_settings)
    confirm_direction(hand, 9, points, 'Outward')
    hand.motor_client._pos[9] = 4094 * RAD_PER_COUNT
    try:
        bridge.arm(hand, frame(settings))
        bridge.targets['middle_pip'] = -15
        for _ in range(65):
            bridge.step(frame(settings, {'middle_pip': -15}))
        assert 0 <= hand.motor_client._pos[9] / RAD_PER_COUNT <= 31
        assert serial.registers[9][46] == 0
        bridge.targets['middle_pip'] = 107
        bridge.step(frame(settings, {'middle_pip': 107}))
        assert bridge.feedback['middle_pip']['reversal_wait']
        assert serial.registers[9][46] == 0
        deadline = monotonic() + 1
        while monotonic() < deadline and not serial.registers[9][46]:
            time.sleep(.005)
            bridge.step(frame(settings, {'middle_pip': 107}))
        assert serial.registers[9][46] & 32768
    finally:
        bridge.stop()


def test_upstream_packet_is_smoothed_into_saved_encoder_interval(hand, recorded_settings):
    bridge, settings, serial = make_bridge(hand, recorded_settings)
    decoder = PacketDecoder('test', 'Right', settings)
    packet = dict(protocol=1, session='test', kind='frame', sequence=1, captured_s=monotonic(),
                  side='Right', unit='deg', confidence=.99, targets=dict.fromkeys(FINGER_JOINTS, 0.0))
    packet['targets']['index_pip'] = 107
    result, _ = decoder.decode(packet)
    try:
        bridge.arm(hand, result)
        previous = bridge.targets['index_pip']
        now = monotonic()
        bridge.last_time = now - .06
        bridge.step(frame(settings, {'index_pip': 107}, 2, stamp=now), now=now)
        mapping = bridge.mappings['index_pip']
        advance = abs(mapping.offset(bridge.targets['index_pip']) - mapping.offset(previous))
        assert .7 * bridge.motor_speed * .06 - 1e-6 <= advance <= bridge.motor_speed * .06 + 1e-6
        trace = bridge.feedback['index_pip']
        assert 1579 <= trace['target_counts'] <= 3076
        assert trace['visual_deg'] == trace['accepted_deg'] == 107
        assert trace['filtered_deg'] == bridge.targets['index_pip']
        assert trace['frame_age_ms'] >= 0
    finally:
        bridge.stop()


@pytest.mark.parametrize('speed', [90, 350, 700])
@pytest.mark.parametrize('interval', [.06, .15])
@pytest.mark.parametrize('direction', [-1, 1])
def test_follow_smoothing_keeps_seventy_percent_of_shared_speed(hand, recorded_settings, speed, interval, direction):
    bridge, settings, _ = make_bridge(hand, recorded_settings)
    save_action_speed(recorded_settings, speed)
    settings['smoothing_s'] = 10.0  # Strong smoothing must not defeat the speed floor.
    settings['max_joint_speed_deg_s'] = 1.0  # Legacy angle cap does not control this bridge.
    try:
        bridge.arm(hand, frame(settings))
        mapping = bridge.mappings['index_pip']
        start = mapping.span // 2
        bridge.targets['index_pip'] = mapping.angle((mapping.start + start) % 4096)
        desired = mapping.angle((mapping.start + start + direction * 300) % 4096)
        now = monotonic()
        bridge.last_time = now - interval
        bridge.step(frame(settings, {'index_pip': desired}, 2, stamp=now), now=now)
        actual = mapping.offset(bridge.targets['index_pip'])
        assert direction * (actual - start) == pytest.approx(speed * .7 * interval)

        # Even the minimum step must not overshoot a nearby target.
        bridge.targets['index_pip'] = mapping.angle((mapping.start + start + direction * 299) % 4096)
        now = monotonic()
        bridge.last_time = now - interval
        bridge.step(frame(settings, {'index_pip': desired}, 3, stamp=now), now=now)
        assert mapping.offset(bridge.targets['index_pip']) == pytest.approx(start + direction * 300)
    finally:
        bridge.stop()


@pytest.mark.parametrize('failure', ['cancel', 'stale'])
def test_delayed_initialization_cannot_send_nonzero_speed_after_visual_lease_expires(hand, recorded_settings, failure):
    from dataclasses import replace
    bridge, settings, serial = make_bridge(hand, recorded_settings)
    cancelled = False
    try:
        bridge.arm(hand, frame(settings), cancelled=lambda: cancelled)
        bridge.targets['index_pip'] = 107
        original = bridge.bus.write_byte
        def interrupted_write(mid, address, value):
            nonlocal cancelled
            original(mid, address, value)
            if address == 40 and value == 1:
                if failure == 'cancel':
                    cancelled = True
                else:
                    bridge._frame = replace(bridge._frame, timestamp=monotonic() - 1)
        bridge.bus.write_byte = interrupted_write
        with pytest.raises(ValueError, match='stopped|stale'):
            bridge.step(frame(settings, {'index_pip': 107}))
        assert not any(address == 46 and value for _, address, value in serial.writes)
    finally:
        bridge.stop()
    assert serial.registers[2][40] == 0


def wait(predicate, heartbeat=lambda: None):
    deadline = monotonic() + 3
    while monotonic() < deadline:
        heartbeat()
        if predicate():
            return
        time.sleep(.005)
    assert predicate()


@pytest.mark.parametrize('failure', ['stale', 'ui', 'settings', 'stop'])
def test_worker_releases_torque_on_loss_or_cancel_and_never_auto_restarts(hand, recorded_settings, failure):
    _, settings, serial = make_bridge(hand, recorded_settings)
    snapshot = Mock(side_effect=lambda: (frame(settings, {'index_pip': 107}, int(monotonic() * 1000)), 'live'))
    tracker = SimpleNamespace(snapshot=snapshot)
    worker = LegacyFollowWorker(tracker, settings, recorded_settings, ui_timeout_s=.35 if failure == 'ui' else None)
    try:
        worker.arm(hand)
        wait(lambda: bool(serial.registers[2][46]), heartbeat=worker.heartbeat)
        if failure == 'stale':
            snapshot.side_effect = lambda: (frame(settings, stamp=monotonic() - 1), 'stale')
        elif failure == 'settings':
            direction_path(hand).write_text('{}')
        elif failure == 'stop':
            worker.stop()
        wait(lambda: not worker.engaged)
        assert serial.registers[2][46] == serial.registers[2][40] == 0
        phase, feedback = worker.control_snapshot()
        assert phase != 'running' and feedback == {}
        count = len(serial.writes)
        worker.heartbeat()
        time.sleep(.08)
        assert len(serial.writes) == count
        if failure in ('settings', 'ui'):
            assert worker.fault  # the UI coordinator must not auto-retry this
        elif failure == 'stale':
            assert worker.fault is None  # fresh visual input can resume
            snapshot.side_effect = lambda: (frame(settings, {'index_pip': 107},
                                                  int(monotonic() * 1000)), 'live')
            worker.arm(hand)
            wait(lambda: bool(serial.registers[2][46]))
            assert worker.engaged
    finally:
        worker.close()


@pytest.mark.parametrize('loss', ['missing', 'targets', 'confidence'])
def test_short_tracking_loss_halts_then_resumes_without_rearming(hand, recorded_settings, loss):
    from dataclasses import replace
    _, settings, serial = make_bridge(hand, recorded_settings)
    mode = ['live']
    def snapshot():
        sample = frame(settings, {'index_pip': 107 if mode[0] == 'live' else 0},
                       int(monotonic() * 1000000))
        if mode[0] == 'lost':
            sample = (None if loss == 'missing' else replace(sample, targets=None)
                      if loss == 'targets' else replace(sample, confidence=.1))
        return sample, mode[0]
    worker = LegacyFollowWorker(SimpleNamespace(snapshot=snapshot), settings, recorded_settings, ui_timeout_s=None)
    try:
        worker.arm(hand)
        wait(lambda: bool(serial.registers[2][46]))
        controller = worker.bridge.controllers['index_pip']
        before = len(serial.writes)
        mode[0] = 'lost'
        wait(lambda: worker.control_snapshot()[0] == 'paused')
        assert serial.registers[2][46] == 0
        assert serial.registers[2][40] == 1
        assert not controller.active
        assert worker.engaged and worker.start_count == 1
        mode[0] = 'recovered'
        wait(lambda: worker.resume_count == 1)
        assert worker.start_count == 1
        assert worker.bridge.controllers['index_pip'] is controller
        assert worker.control_snapshot()[0] == 'running'
        assert worker.bridge.feedback['index_pip']['visual_deg'] == 0
        assert not any(address in (MODE, TORQUE) for _, address, _ in serial.writes[before:])
    finally:
        worker.close()
    assert serial.registers[2][46] == serial.registers[2][40] == 0


@pytest.mark.parametrize('end', ['expired', 'stop', 'ui', 'settings'])
def test_paused_tracking_keeps_stop_and_fault_guards(hand, recorded_settings, end):
    from dataclasses import replace
    _, settings, serial = make_bridge(hand, recorded_settings)
    lost = [False]
    def snapshot():
        sample = frame(settings, {'index_pip': 107}, int(monotonic() * 1000000))
        return (replace(sample, targets=None) if lost[0] else sample), 'test'
    worker = LegacyFollowWorker(SimpleNamespace(snapshot=snapshot), settings, recorded_settings,
                                ui_timeout_s=.35 if end == 'ui' else None)
    try:
        worker.arm(hand)
        wait(lambda: bool(serial.registers[2][46]), heartbeat=worker.heartbeat)
        lost[0] = True
        wait(lambda: worker.control_snapshot()[0] == 'paused', heartbeat=worker.heartbeat)
        if end == 'stop':
            worker.stop()
        elif end == 'ui':
            with worker._lock:
                worker._ui_heartbeat = monotonic() - 1
        elif end == 'settings':
            direction_path(hand).write_text('{}')
            lost[0] = False
        wait(lambda: not worker.engaged)
        assert serial.registers[2][46] == serial.registers[2][40] == 0
        assert worker.start_count == 1 and worker.resume_count == 0
        assert bool(worker.fault) == (end in ('settings', 'ui'))
    finally:
        worker.close()


def test_frame_expiring_inside_motor_cycle_uses_new_capture_without_reinitializing(hand, recorded_settings):
    from orca_core.vision.follow import TrackingUnavailable
    _, settings, serial = make_bridge(hand, recorded_settings)
    def snapshot():
        return frame(settings, {'index_pip': 107}, int(monotonic() * 1000000)), 'live'
    worker = LegacyFollowWorker(SimpleNamespace(snapshot=snapshot), settings, recorded_settings, ui_timeout_s=None)
    try:
        worker.arm(hand)
        wait(lambda: bool(serial.registers[2][46]))
        step = worker.bridge.step
        expired = []
        def expire_once(sample):
            if not expired:
                expired.append(True)
                raise TrackingUnavailable('Frame expired during serial reads')
            return step(sample)
        worker.bridge.step = expire_once
        wait(lambda: worker.resume_count == 1)
        assert worker.start_count == 1 and worker.fault is None
        assert worker.control_snapshot()[0] == 'running'
    finally:
        worker.close()


@pytest.mark.parametrize('guarded', [False, True])
def test_full_hand_startup_finishes_zero_speed_setup_before_live_commands(hand, recorded_settings, monkeypatch, guarded):
    joints = ('index_mcp', 'index_pip', 'middle_mcp', 'middle_pip',
              'ring_mcp', 'ring_pip', 'pinky_mcp', 'pinky_pip')
    _, settings, serial = make_bridge(hand, recorded_settings, joints)
    if guarded:
        from orca_core.vision.collision_guard import CollisionGuard
        _, maps, _ = build_mappings(hand, settings, recorded_settings)
        guard = Mock()
        guard.maps = maps
        guard.model.check.return_value = SimpleNamespace(safe=True)
        guard.message = 'Guard ready'
        guard.decide.return_value = 30
        def read_pose(bus):
            positions = {j: bus.read_position(m.motor) for j, m in maps.items()}
            return positions, {j: m.angle(positions[j]) for j, m in maps.items()}
        guard.read_pose.side_effect = read_pose
        monkeypatch.setattr(CollisionGuard, 'create', Mock(return_value=guard))
    tracker = SimpleNamespace(snapshot=lambda: (
        frame(settings, dict.fromkeys(joints, 85), int(monotonic() * 1000)), 'live'))
    worker = LegacyFollowWorker(tracker, settings, recorded_settings, ui_timeout_s=None)
    try:
        worker.arm(hand)
        deadline = monotonic() + 4
        while monotonic() < deadline:
            if all(serial.registers[hand.config.joint_to_motor_map[j]][46] for j in joints):
                break
            time.sleep(.01)
        assert worker.bridge.active, worker.snapshot()
        assert all(serial.registers[hand.config.joint_to_motor_map[j]][46] for j in joints), worker.snapshot()
        first_speed = next(i for i, (_, address, value) in enumerate(serial.writes) if address == 46 and value)
        prepared_before_motion = {mid for mid, address, value in serial.writes[:first_speed]
                                  if address == 40 and value == 1}
        assert prepared_before_motion == {hand.config.joint_to_motor_map[j] for j in joints}
    finally:
        worker.close()
