import json
import threading
from unittest.mock import Mock

import pytest

from orca_core.connect_recovery import recover_on_connect, recovery_target
from orca_core.legacy_control import LegacyLimits
from orca_core.legacy_motion import TORQUE
from orca_core.hardware.sts3215_client import RAD_PER_COUNT
from orca_core.launcher import ConnectionController
from orca_core.commissioning import limit_store_path, recorded_endpoints
from orca_core.manual_limits import confirm_direction
from orca_core.motor_poses import save_pose
from orca_core.vision.axis_calibration import FLEXION_JOINTS, THUMB_JOINTS
from tests.test_commissioning import hand, recorded_settings
from tests.legacy_serial_fixture import attach_serial
from tests.test_launcher import fake_hand


def test_cross_zero_midpoint_uses_confirmed_arc():
    limits = Mock()
    limits.ready.return_value = True
    limits.arc_for.return_value = (3643, 1644)
    limits.distance_to_limit = LegacyLimits.distance_to_limit
    start, _, target = recovery_target(limits, 1, 1192)
    assert (start + target) % 4096 == 369
    assert recovery_target(limits, 1, 0) == (3643, 1644, 822)
    assert recovery_target(limits, 1, 2047) == (3643, 1644, 822)


@pytest.mark.parametrize('kind', ['inside_low', 'inside_high', 'midpoint', 'near', 'far', 'cancelled', 'changed'])
def test_connection_centers_in_range_and_near_positions_and_releases_torque(hand, recorded_settings, kind):
    serial = attach_serial(hand)
    hand.config.motor_ids[:] = [2]
    limits = LegacyLimits(hand, recorded_settings)
    start, span = limits.arc_for(2, limits.directions)
    position = (start + span + (1 if kind in ('near', 'cancelled', 'changed') else 10)) % 4096
    if kind == 'midpoint':
        position = (start + span // 2) % 4096
    elif kind.startswith('inside'):
        position = (start + span // 2 + (-30 if kind == 'inside_low' else 30)) % 4096
    hand.motor_client._pos[2] = position * RAD_PER_COUNT
    cancel = threading.Event()
    cancel.wait = lambda seconds: False  # Simulated serial advances on feedback reads.
    report = Mock()
    if kind == 'cancelled':
        report.side_effect = lambda message: cancel.set()
    if kind == 'changed':
        report.side_effect = lambda message: recorded_settings.write_text('{}')
    original_timeout = serial.timeout
    if kind == 'changed':
        with pytest.raises(RuntimeError, match='records changed'):
            recover_on_connect(hand, recorded_settings, cancel, report, pose_id='midpoint')
    else:
        message = recover_on_connect(hand, recorded_settings, cancel, report, pose_id='midpoint')
        if kind in ('near', 'far', 'inside_low', 'inside_high'):
            assert 'Moved to midpoint: 2' in message
            final = hand.motor_client._pos[2] / RAD_PER_COUNT
            assert abs(final - (start + span / 2) % 4096) <= 4
            assert any(mid == 2 and addr == 46 and value for mid, addr, value in serial.writes)
        elif kind == 'cancelled':
            assert 'cancelled' in message
    if kind not in ('near', 'far', 'inside_low', 'inside_high'):
        assert not serial.writes
    assert serial.registers[2][TORQUE] == 0
    assert serial.timeout == original_timeout


def test_stop_during_motion_releases_before_return(hand, recorded_settings):
    serial = attach_serial(hand)
    hand.config.motor_ids[:] = [2]
    limits = LegacyLimits(hand, recorded_settings)
    start, span = limits.arc_for(2, limits.directions)
    hand.motor_client._pos[2] = ((start + span + 1) % 4096) * RAD_PER_COUNT
    cancel = threading.Event()
    cancel.wait = lambda seconds: cancel.set()
    assert 'cancelled' in recover_on_connect(hand, recorded_settings, cancel, Mock(), pose_id='midpoint')
    assert serial.registers[2][TORQUE] == 0
    assert serial.registers[2][46] == 0


def test_repeated_limits_keep_the_same_calibration_revision(hand, recorded_settings):
    from orca_core.legacy_control import LegacyMarkSession, LegacyMarkWorker
    from orca_core.motor_poses import calibration_signature
    from tests.test_legacy_control import wait

    attach_serial(hand)
    points = {'lower': {'direction': 'Inward', 'position_counts': 1500},
              'upper': {'direction': 'Outward', 'position_counts': 2700}}
    data = {'motors': {'2': {'endpoints': points, 'pose_calibration_revision': 'unchanged'}}}
    limit_store_path(hand).write_text(json.dumps(data), encoding='utf-8')
    confirm_direction(hand, 2, points, 'Outward')
    settings = json.loads(recorded_settings.read_text(encoding='utf-8'))
    settings['hardware']['confirmed'] = True
    recorded_settings.write_text(json.dumps(settings), encoding='utf-8')
    before = calibration_signature(hand, LegacyLimits(hand, recorded_settings), 2)
    worker = LegacyMarkWorker(LegacyMarkSession(hand, 'index_pip', (0, 4095), None, True, recorded_settings))
    try:
        for side, point in points.items():
            hand.motor_client._pos[2] = point['position_counts'] * RAD_PER_COUNT
            assert worker.submit('mark', (side, 'Index tip', point['direction'], '', None))
            wait(worker, lambda: worker.snapshot()[1])
    finally:
        worker.close()
    assert calibration_signature(hand, LegacyLimits(hand, recorded_settings), 2) == before
    assert json.loads(recorded_settings.read_text(encoding='utf-8'))['hardware']['confirmed']


@pytest.mark.parametrize('name', ['rock', 'paper', 'Full-hand grasp', 'power_grasp', 'Custom action', 'Spread then grasp'])
def test_finger_and_thumb_overlap_uses_measured_halfway_across_encoder_zero(hand, recorded_settings, name):
    serial = attach_serial(hand)
    ids = hand.config.joint_to_motor_map
    finger_ids, thumb_ids = {ids[j] for j in FLEXION_JOINTS}, {ids[j] for j in THUMB_JOINTS}
    opening = name == 'paper'
    lead, follow = (thumb_ids, finger_ids) if opening else (finger_ids, thumb_ids)
    arc = (3500, 1500)
    rows, targets, origins, goals = {}, {}, {}, {}
    for mid in sorted(finger_ids | thumb_ids):
        # An unnamed grasp is inferred from measured travel on both encoder directions.
        upward_is_flexion = name != 'Custom action' or mid % 2 == 0
        lower, upper = ('Outward', 'Inward') if upward_is_flexion else ('Inward', 'Outward')
        points = {'lower': {'direction': lower, 'position_counts': arc[0]},
                  'upper': {'direction': upper, 'position_counts': (arc[0] + arc[1]) % 4096}}
        rows[str(mid)] = {'endpoints': points}
        confirm_direction(hand, mid, points, upper)
        low, high = 350, 750 + 10 * mid
        reverse = opening or (name == 'Custom action' and not upward_is_flexion and mid in finger_ids)
        origins[mid], goals[mid] = (high, low) if reverse else (low, high)
        hand.motor_client._pos[mid] = ((arc[0] + origins[mid]) % 4096) * RAD_PER_COUNT
        targets[str(mid)] = dict(position_counts=(arc[0] + goals[mid]) % 4096, speed_counts_s=180)
    limit_store_path(hand).write_text(json.dumps({'motors': rows}), encoding='utf-8')
    pose = save_pose(hand, recorded_settings, None, name, targets)
    original_store = serial.store
    first_nonzero = []
    gate_observation = {}

    def observe(mid, address, data):
        if address == 46 and int.from_bytes(data, 'little'):
            first_nonzero.append(mid)
            if mid in follow and not gate_observation:
                for motor in lead:
                    position = round(hand.motor_client._pos[motor] / RAD_PER_COUNT) % 4096
                    gate_observation[motor] = LegacyLimits.position_offset(position, arc)
        return original_store(mid, address, data)

    serial.store = observe
    cancel = threading.Event()
    cancel.wait = lambda seconds: False
    assert 'Moved to' in recover_on_connect(hand, recorded_settings, cancel, Mock(), pose_id=pose)
    assert first_nonzero[0] in lead and set(gate_observation) == lead
    progress = [(gate_observation[mid] - origins[mid]) / (goals[mid] - origins[mid]) for mid in lead]
    assert min(progress) >= .5
    assert min(progress) < .95
    assert all(serial.registers[mid][TORQUE] == 0 for mid in finger_ids | thumb_ids)


@pytest.mark.parametrize('direction', [1, -1])
def test_opening_continues_when_thumb_reaches_tolerance_before_halfway(hand, recorded_settings, direction):
    serial = attach_serial(hand)
    limits = LegacyLimits(hand, recorded_settings)
    targets = {}
    for mid, move in ((16, 4 * direction), (2, 30)):
        start, span = limits.arc_for(mid, limits.directions)
        goal = (start + span // 2) % 4096
        hand.motor_client._pos[mid] = ((goal - move) % 4096) * RAD_PER_COUNT
        targets[str(mid)] = dict(position_counts=goal, speed_counts_s=60)

    pose = save_pose(hand, recorded_settings, None, 'paper', targets)
    result = recover_on_connect(
        hand, recorded_settings, threading.Event(), Mock(),
        pose_id=pose, speed_cap=60, require_all=True,
    )

    assert result.success
    writes = [mid for mid, address, value in serial.writes if address == 46 and value]
    assert writes.index(16) < writes.index(2)


@pytest.mark.parametrize('name', ['Pinch', 'Scissors', 'Initial state', 'Left-hand single finger', 'Fingers together', 'Spread then grasp'])
def test_mixed_pose_first_moves_thumb_toward_paper_then_to_final_target(hand, recorded_settings, name):
    serial = attach_serial(hand)
    limits = LegacyLimits(hand, recorded_settings)
    thumb, finger, side = 16, 2, 4
    spread_first = name == 'Spread then grasp'
    arcs = {mid: limits.arc_for(mid, limits.directions) for mid in (thumb, finger, side)}
    sign = 1 if limits.directions[finger] == 'Inward' else -1
    origins = {thumb: 440, finger: 440, side: 140}
    goals = {thumb: 480, finger: 440 + (75 if spread_first else -75) * sign, side: 200}
    open_thumb = 240

    def counts(mid, offset):
        return (arcs[mid][0] + offset) % 4096

    def target(mid, offset):
        return dict(position_counts=counts(mid, offset), speed_counts_s=180)

    for mid, value in origins.items():
        hand.motor_client._pos[mid] = counts(mid, value) * RAD_PER_COUNT
    save_pose(hand, recorded_settings, None, 'paper', {str(thumb): target(thumb, open_thumb)})
    pose = save_pose(hand, recorded_settings, None, name, {str(mid): target(mid, goal) for mid, goal in goals.items()})
    original_store = serial.store
    events = []

    def observe(mid, address, payload):
        speed = int.from_bytes(payload, 'little')
        if address == 46 and speed:
            observed = {mid: LegacyLimits.position_offset(round(hand.motor_client._pos[mid] / RAD_PER_COUNT), arc)
                        for mid, arc in arcs.items()}
            events.append((mid, bool(speed & 32768), observed))
        return original_store(mid, address, payload)

    serial.store = observe
    result = recover_on_connect(hand, recorded_settings, threading.Event(), Mock(), pose_id=pose, require_all=True)
    assert result.success and events[0][:2] == (thumb, True)
    first_finger = next(i for i, (mid, _, _) in enumerate(events) if mid in (finger, side))
    assert events[first_finger][2][thumb] <= (origins[thumb] + open_thumb) / 2
    return_thumb = next(i for i, (mid, negative, _) in enumerate(events) if mid == thumb and not negative)
    assert abs(events[return_thumb][2][finger] - goals[finger]) <= 3
    if spread_first:
        first_flex = next(i for i, (mid, _, _) in enumerate(events) if mid == finger)
        assert events[first_finger][0] == side
        assert abs(events[first_flex][2][side] - goals[side]) <= 8


@pytest.mark.parametrize('name', ['Pinch', 'Scissors'])
def test_thumb_returns_halfway_through_relevant_finger_motion(hand, recorded_settings, name):
    serial = attach_serial(hand)
    limits = LegacyLimits(hand, recorded_settings)
    axes = hand.config.joint_to_motor_map
    thumb = axes['thumb_dip']
    index = {axes['index_mcp'], axes['index_pip']}
    flexion = {axes[joint] for joint in FLEXION_JOINTS}
    arcs = {mid: limits.arc_for(mid, limits.directions) for mid in flexion | {thumb}}
    starts = {mid: span // 3 for mid, (_, span) in arcs.items()}
    movement = {mid: 5 if mid == axes['middle_pip'] else 220 if mid in index else 90 for mid in flexion}
    if name == 'Scissors':
        movement[axes['ring_mcp']] = 310
    open_thumb = starts[thumb] - 90

    def position(mid):
        raw = round(hand.motor_client._pos[mid] / RAD_PER_COUNT) % 4096
        return LegacyLimits.position_offset(raw, arcs[mid])

    def target(mid, offset):
        return dict(position_counts=(arcs[mid][0] + offset) % 4096, speed_counts_s=180)

    for mid, start in starts.items():
        hand.motor_client._pos[mid] = target(mid, start)['position_counts'] * RAD_PER_COUNT
    save_pose(hand, recorded_settings, None, 'paper', {str(thumb): target(thumb, open_thumb)})
    motors = {str(mid): target(mid, starts[mid] + distance) for mid, distance in movement.items()}
    motors[str(thumb)] = target(thumb, starts[thumb] + 100)
    pose = save_pose(hand, recorded_settings, None, name, motors)
    original_store = serial.store
    first_finger, retract = [], []

    def observe(mid, address, payload):
        speed = int.from_bytes(payload, 'little')
        if address == 46 and speed:
            if mid in flexion and not first_finger:
                first_finger.append(position(thumb))
            if mid == thumb and not speed & 32768 and not retract:
                retract.append({mid: position(mid) for mid in arcs})
        return original_store(mid, address, payload)

    serial.store = observe
    result = recover_on_connect(hand, recorded_settings, threading.Event(), Mock(), pose_id=pose, require_all=True)
    assert result.success
    assert first_finger[0] <= (starts[thumb] + open_thumb) / 2
    assert abs(retract[0][thumb] - open_thumb) <= 3
    selected = index if name == 'Pinch' else flexion
    actual = {mid: retract[0][mid] - starts[mid] for mid in selected}
    assert all(distance >= movement[mid] / 2 or movement[mid] - distance <= 3 for mid, distance in actual.items())
    assert any(distance < .9 * movement[mid] for mid, distance in actual.items())


def test_all_17_marked_motors_center_including_cross_zero_wrist(hand, recorded_settings):
    serial = attach_serial(hand)
    points = {'lower': {'direction': 'Outward', 'position_counts': 3643},
              'upper': {'direction': 'Inward', 'position_counts': 1191}}
    store = limit_store_path(hand)
    motors = {}
    for joint, mid in hand.config.joint_to_motor_map.items():
        pair = points if mid == 1 else recorded_endpoints(hand, joint, recorded_settings)
        for point in pair.values():
            point['source'] = 'operator_mark'
        motors[str(mid)] = {'endpoints': pair}
        confirm_direction(hand, mid, pair, pair['upper']['direction'])
    store.write_text(json.dumps({'motors': motors}))
    limits = LegacyLimits(hand, recorded_settings)
    expected = {}
    for mid in hand.config.motor_ids:
        assert limits.ready(mid)
        start, span = limits.arc_for(mid, limits.directions)
        expected[mid] = (start + span / 2) % 4096
        position = 4090 if mid == 1 else (round(expected[mid]) + (20 if mid % 2 else -20)) % 4096
        hand.motor_client._pos[mid] = position * RAD_PER_COUNT
    original_records = store.read_bytes()
    cancel = threading.Event()
    cancel.wait = lambda seconds: False
    result = recover_on_connect(hand, recorded_settings, cancel, Mock(), pose_id='midpoint')
    assert 'Skipped' not in result
    assert {mid for mid, address, value in serial.writes if address == 46 and value} == set(range(1, 18))
    first_moves = {mid: next(i for i, (m, addr, value) in enumerate(serial.writes)
                            if m == mid and addr == 46 and value) for mid in range(1, 18)}
    first_stop = min(i for i, (mid, addr, value) in enumerate(serial.writes)
                     if addr == 46 and value == 0 and i > first_moves[mid])
    assert max(first_moves.values()) < first_stop  # All 17 start before any finishes.
    assert any(addr == 46 and (value & 32767) == 180 for _, addr, value in serial.writes)
    wrist_stop = next(i for i, (mid, addr, value) in enumerate(serial.writes)
                      if mid == 1 and addr == 46 and value == 0 and i > first_moves[1])
    assert first_stop < wrist_stop  # Nearby fingers stop while the wrist continues.
    for mid, target in expected.items():
        position = hand.motor_client._pos[mid] / RAD_PER_COUNT
        assert abs((position - target + 2048) % 4096 - 2048) <= 4
        assert serial.registers[mid][TORQUE] == 0
    assert store.read_bytes() == original_records


@pytest.mark.parametrize('failure', ['cancel', 'poll', 'launch'])
def test_parallel_recovery_stops_every_motor_on_cancel_or_failure(hand, recorded_settings, monkeypatch, failure):
    serial = attach_serial(hand)
    hand.config.motor_ids[:] = [2, 3]
    limits = LegacyLimits(hand, recorded_settings)
    for mid in (2, 3):
        start, span = limits.arc_for(mid, limits.directions)
        hand.motor_client._pos[mid] = ((start + span / 2 - 100) % 4096) * RAD_PER_COUNT
    cancel = threading.Event()
    cancel.wait = lambda seconds: cancel.set()
    if failure == 'poll':
        from orca_core.legacy_control import ObservedBus
        original = ObservedBus.read_position
        def read_position(bus, mid):
            if serial.registers[2][46] and serial.registers[3][46]:
                raise RuntimeError('feedback failed')
            return original(bus, mid)
        monkeypatch.setattr(ObservedBus, 'read_position', read_position)
    elif failure == 'launch':
        original = serial.store
        def store(mid, address, data):
            original(mid, address, data)
            if address == 46 and int.from_bytes(data, 'little'):
                raise RuntimeError('partial launch failed')
        monkeypatch.setattr(serial, 'store', store)
    if failure == 'cancel':
        assert 'cancelled' in recover_on_connect(hand, recorded_settings, cancel, Mock(), pose_id='midpoint')
    else:
        with pytest.raises(RuntimeError, match='failed'):
            recover_on_connect(hand, recorded_settings, cancel, Mock(), pose_id='midpoint')
    for mid in (2, 3):
        assert serial.registers[mid][46] == 0
        assert serial.registers[mid][TORQUE] == 0


def test_unresponsive_ui_cancels_motion(hand, recorded_settings):
    serial = attach_serial(hand)
    hand.config.motor_ids[:] = [2]
    limits = LegacyLimits(hand, recorded_settings)
    start, span = limits.arc_for(2, limits.directions)
    hand.motor_client._pos[2] = ((start + span + 1) % 4096) * RAD_PER_COUNT
    cancel = threading.Event()
    alive = [True]
    cancel.wait = lambda seconds: alive.__setitem__(0, False)
    result = recover_on_connect(hand, recorded_settings, cancel, Mock(), ui_alive=lambda: alive[0], pose_id='midpoint')
    assert 'cancelled' in result
    assert serial.registers[2][TORQUE] == 0
    assert serial.registers[2][46] == 0


def test_close_waits_for_recovery_release(monkeypatch, tmp_path):
    entered, released = threading.Event(), threading.Event()
    def recovery(hand, settings, cancel, report, **kwargs):
        entered.set()
        assert cancel.wait(2)
        released.set()
        return 'Recovery cancelled'
    monkeypatch.setattr('orca_core.connect_recovery.recover_on_connect', recovery)
    device = fake_hand()
    controller = ConnectionController(lambda **kw: device, tmp_path / 'vision_teleop.json')
    controller.connect('')
    assert entered.wait(2)
    controller.close()
    assert released.is_set()
    assert controller.snapshot()[0] == 'closed'
    device.disconnect.assert_called_once()


def test_controls_stay_unavailable_until_recovery_returns(monkeypatch, tmp_path):
    entered, stopped = threading.Event(), threading.Event()
    def recovery(hand, settings, cancel, report, **kwargs):
        report('Moving to midpoint')
        entered.set()
        assert cancel.wait(2)
        stopped.set()
        return 'Recovery cancelled'
    monkeypatch.setattr('orca_core.connect_recovery.recover_on_connect', recovery)
    device = fake_hand()
    controller = ConnectionController(lambda **kw: device, tmp_path / 'vision_teleop.json')
    controller.connect('')
    assert entered.wait(2)
    assert controller.snapshot() == ('recovering', 'Moving to midpoint', None)
    assert not controller.connect('')
    assert controller.disconnect()
    controller._connect_thread.join(2)
    assert stopped.is_set()
    assert controller.snapshot()[0] == 'disconnected'
    device.disconnect.assert_called_once()
    controller.close()
