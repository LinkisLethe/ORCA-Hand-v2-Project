"""Full-hand learned following with coupled roots, using simulated serial only."""
import copy
import json
from dataclasses import replace
from types import SimpleNamespace

import pytest

from tests.test_commissioning import hand, recorded_settings
from tests.test_legacy_vision import make_bridge, frame
from orca_core.commissioning import limit_store_path, read_limit_store, recorded_endpoints
from orca_core.manual_limits import confirm_direction
from orca_core.legacy_control import LegacyLimits
from orca_core.hardware.sts3215_client import RAD_PER_COUNT
from orca_core.motor_poses import save_pose
from orca_core.utils.timing import monotonic
from orca_core.vision.demonstration import context, signature, make_record, save_store
from orca_core.vision.upstream import FINGER_JOINTS
from orca_core.vision.legacy_follow import LegacyFollowWorker
from tests.test_legacy_vision import wait


@pytest.mark.parametrize('method, independent_fingers, recalibrated', [
    ('pose_learning_v1', False, False), ('pose_learning_v2', False, False),
    ('pose_learning_v1', True, False), ('pose_learning_v2', True, False),
    ('pose_learning_v2', True, True),
])
def test_full_hand_learned_path_predicts_drives_stops_and_rearms(
        hand, recorded_settings, method, independent_fingers, recalibrated):
    bridge, settings, serial = make_bridge(hand, recorded_settings, sorted(FINGER_JOINTS))
    points = copy.deepcopy(recorded_endpoints(hand, 'thumb_abd', recorded_settings))
    for point in points.values():
        point['direction'] = {'Left': 'Up', 'Right': 'Down'}.get(point['direction'], point['direction'])
    confirm_direction(hand, 14, points, points['upper']['direction'])
    limits = LegacyLimits(hand, recorded_settings)
    signatures = {j: signature(limits, hand.config.joint_to_motor_map[j]) for j in FINGER_JOINTS}
    poses, pose_ids = [], []
    for name, fraction, angle in [('paper', .25, 10), ('rock', .75, 70)]:
        positions = {j: round(s['start'] + s['span'] * fraction) % 4096 for j, s in signatures.items()}
        sample = dict(angles=dict.fromkeys(FINGER_JOINTS, angle),
                      spreads=dict.fromkeys(FINGER_JOINTS, 1.), frames=30)
        poses.append(make_record(name, sample, positions, signatures, context(hand, settings, recorded_settings)))
        pose_ids.append(save_pose(hand, recorded_settings, None, name,
            {str(signatures[j]['motor']): dict(position_counts=p, speed_counts_s=180)
             for j, p in positions.items()}))
    settings['thumb_root_hold'] = dict(pose_ids=pose_ids)
    if independent_fingers:
        settings['finger_pose_follow'] = dict(pose_ids=pose_ids)
    settings['thumb_follow_response'] = dict(thumb_mcp=2., thumb_dip=2.5)
    poses[0]['name'] = 'Naturally open'
    save_store(recorded_settings, dict(version=1, enabled=True, method=method, poses=poses))
    if recalibrated:
        store = read_limit_store(hand)
        store['motors'].setdefault('2', {})['pose_calibration_revision'] = 'new-mark'
        limit_store_path(hand).write_text(json.dumps(store), encoding='utf-8')

    def observation(values=None, sequence=1, stamp=None):
        from tests.test_finger_pose import articulated
        return replace(frame(settings, values, sequence, stamp),
                       world_landmarks=tuple(map(tuple, articulated())))

    for cycle in range(2):
        # Reset simulated feedback to a known paired pose before each arm.
        for j, row in poses[0]['joints'].items():
            hand.motor_client._pos[signatures[j]['motor']] = row['position'] * RAD_PER_COUNT
        serial.writes.clear()
        try:
            bridge.arm(hand, observation())
            assert len(bridge.mappings) == (15 if recalibrated else 16), bridge.skipped
            if recalibrated:
                assert bridge.skipped == {'index_pip': 'pose target needs confirmation'}
                assert 'index_pip' not in bridge.controllers
                assert 'index_pip' not in bridge.root_path.references
            else:
                assert not bridge.skipped
            assert not serial.writes
            bridge.prepare_tracking(lambda: (observation(), 'fresh'), lambda: False)
            for sequence in range(1, 5):
                now = monotonic()
                bridge.last_time = now - .06
                bridge.step(observation(dict.fromkeys(FINGER_JOINTS, 70), sequence, now), now)
                assert len(bridge.feedback) == len(bridge.mappings)
                assert bridge.fixed_roots == bridge.root_path.targets(bridge.root_progress)
                for j, row in bridge.feedback.items():
                    mapping = bridge.mappings[j]
                    offset = LegacyLimits.position_offset(row['target_counts'], (mapping.start, mapping.span))
                    assert mapping.margin <= offset <= mapping.span - mapping.margin
            moved = {mid for mid, address, value in serial.writes if address == 46 and value}
            assert any(signatures[j]['motor'] in moved for j in FINGER_JOINTS if not j.startswith('thumb_'))
            assert {14, 17} <= moved
        finally:
            bridge.stop()
        if recalibrated:
            assert not any(mid == 2 for mid, _, _ in serial.writes)
        assert all(serial.registers[s['motor']][40] == serial.registers[s['motor']][46] == 0
                   for s in signatures.values())


def test_reverse_motion_fault_preserves_detailed_diagnostics_and_releases_torque(hand, recorded_settings):
    _, settings, serial = make_bridge(hand, recorded_settings)
    tracker = SimpleNamespace(snapshot=lambda: (
        frame(settings, {'index_pip': 107}, int(monotonic() * 1000)), 'live'))
    worker = LegacyFollowWorker(tracker, settings, recorded_settings, ui_timeout_s=None)
    try:
        worker.arm(hand)
        wait(lambda: bool(serial.registers[2][46]))
        with hand.motor_client._bus_lock:
            controller = worker.bridge.controllers['index_pip']
            origin = controller.start_positions[2]
            # Simulate feedback contrary to the command, beyond the original threshold.
            hand.motor_client._pos[2] = (origin - controller.direction * 30) * RAD_PER_COUNT
        diagnostic = recorded_settings.parent / '.cache' / 'vision_follow_live.json'
        wait(lambda: not worker.engaged and diagnostic.exists() and
             json.loads(diagnostic.read_text(encoding='utf-8'))['phase'] == 'fault')
        report = json.loads(diagnostic.read_text(encoding='utf-8'))
        assert report['phase'] == 'fault'
        fault = report['motor_faults']['index_pip']
        assert fault['motor'] == 2
        assert fault['start_position'] == origin
        assert fault['delta_counts'] * fault['command_direction'] < -3
        assert fault['elapsed_s'] >= 0 and fault['speed_command'] > 0
        assert serial.registers[2][40] == serial.registers[2][46] == 0
    finally:
        worker.close()


def test_direction_check_can_be_disabled_without_disabling_limit_or_camera_stop(hand, recorded_settings):
    bridge, settings, serial = make_bridge(hand, recorded_settings)
    settings['check_motion_direction'] = False
    try:
        bridge.arm(hand, frame(settings))
        bridge.prepare_tracking(lambda: (frame(settings), 'live'), lambda: False)
        bridge.targets['index_pip'] = 107
        bridge.last_time = monotonic()
        bridge.step(frame(settings))
        controller = bridge.controllers['index_pip']
        assert controller.direction == -1 and controller.active
        hand.motor_client._pos[2] = (controller.start_positions[2] + 12) * RAD_PER_COUNT
        bridge.step(frame(settings))
        assert bridge.active and controller.active and controller.last_fault is None
        mapping = bridge.mappings['index_pip']
        hand.motor_client._pos[2] = ((mapping.start + mapping.margin) % 4096) * RAD_PER_COUNT
        bridge.step(frame(settings))
        assert serial.registers[2][46] == 0
        with pytest.raises(ValueError, match='stale'):
            bridge.step(frame(settings, stamp=monotonic() - 1))
    finally:
        bridge.stop()
    assert serial.registers[2][46] == serial.registers[2][40] == 0


@pytest.mark.parametrize('stop_at_target_first', [False, True])
def test_reverse_command_waits_for_feedback_to_settle_without_disabling_direction_check(
        hand, recorded_settings, monkeypatch, stop_at_target_first):
    bridge, settings, serial = make_bridge(hand, recorded_settings)
    try:
        bridge.arm(hand, frame(settings))
        bridge.prepare_tracking(lambda: (frame(settings), 'live'), lambda: False)
        clock = [monotonic()]
        monkeypatch.setattr('orca_core.vision.legacy_follow.monotonic', lambda: clock[0])
        def step():
            bridge.last_time = clock[0]  # Keep the explicit target for this control test.
            bridge.step(frame(settings, stamp=clock[0]), clock[0])
        bridge.targets['index_pip'] = 107
        step()
        assert serial.registers[2][46] & 32768
        if stop_at_target_first:
            bridge.targets['index_pip'] = bridge.mappings['index_pip'].angle(
                round(hand.motor_client._pos[2] / RAD_PER_COUNT))
            step()
            assert serial.registers[2][46] == 0
        bridge.targets['index_pip'] = -15
        step()
        assert bridge.feedback['index_pip']['reversal_wait']
        assert serial.registers[2][46] == 0
        # Residual travel in the OLD direction restarts the stationary window.
        hand.motor_client._pos[2] -= 5 * RAD_PER_COUNT
        clock[0] += .02
        step()
        clock[0] += .08
        step()
        assert serial.registers[2][46] == 0
        clock[0] += .03
        step()
        assert not bridge.feedback['index_pip']['reversal_wait']
        assert 0 < serial.registers[2][46] < 32768
        # Once the reverse command actually starts, the original check still applies.
        controller = bridge.controllers['index_pip']
        hand.motor_client._pos[2] = (controller.start_positions[2] - 20) * RAD_PER_COUNT
        with pytest.raises(RuntimeError, match='Unexpected movement direction'):
            step()
        assert serial.registers[2][46] == 0
    finally:
        bridge.stop()
