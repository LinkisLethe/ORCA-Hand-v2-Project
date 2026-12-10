"""Compare the extracted controller with the working original and its wire protocol."""
import ast
import copy
import json
import time
from pathlib import Path
from unittest.mock import Mock

import pytest

from tests.test_commissioning import hand, recorded_settings
from tests.legacy_serial_fixture import SerialServo, attach_serial
from orca_core.legacy_motion import LegacyBus, StepController, TORQUE
from orca_core.legacy_control import LegacyLimits, LegacyJogWorker, LegacyMarkSession, LegacyMarkWorker
from orca_core.manual_limits import direction_path, confirm_direction
from orca_core.commissioning import limit_store_path, recorded_endpoints, read_limit_store
from orca_core.hardware.sts3215_client import RAD_PER_COUNT


def wait(worker, predicate):
    deadline = time.monotonic() + 4
    while time.monotonic() < deadline:
        if predicate():
            return
        time.sleep(0.01)
    pytest.fail(str(worker.snapshot()))


def test_stop_reports_motor_with_unconfirmed_torque_and_checks_the_others():
    bus = Mock()
    controller = StepController(bus, Mock())
    controller.modified.update((2, 3))

    def readback(mid, address, expected):
        assert (address, expected) == (TORQUE, 0)
        if mid == 2:
            raise RuntimeError('torque still on')

    bus.verify_byte.side_effect = readback
    with pytest.raises(RuntimeError, match='Torque release unconfirmed for motors: 2'):
        controller.stop()
    assert [call.args for call in bus.write_byte.call_args_list] == [(2, TORQUE, 0), (3, TORQUE, 0)]
    assert [call.args for call in bus.verify_byte.call_args_list] == [(2, TORQUE, 0), (3, TORQUE, 0)]


@pytest.mark.parametrize('code, reasons', [(1, ['Input voltage error']), (21, ['Input voltage error', 'Overheating', 'Unknown alarm bits 0x10'])])
def test_joint_alarm_shows_motor_and_records_last_valid_feedback(hand, recorded_settings, monkeypatch, code, reasons):
    monkeypatch.setenv('ORCA_LANGUAGE', 'zh')
    serial = attach_serial(hand)
    reply = serial.reply

    def reply_with_alarm(mid, payload=b''):
        if mid == 7 and len(payload) == 2 and serial.registers[7][46]:
            body = bytes([mid, len(payload) + 2, code]) + payload
            serial.incoming.extend(b'\xff\xff' + body + bytes([~sum(body) & 255]))
        else:
            reply(mid, payload)

    monkeypatch.setattr(serial, 'reply', reply_with_alarm)
    with hand.motor_client._bus_lock:
        limits = LegacyLimits(hand, recorded_settings)
        start, span = limits.arc_for(7, limits.directions)
        position = (start + span // 2) % 4096
        hand.motor_client._pos[7] = position * RAD_PER_COUNT
    worker = LegacyJogWorker(hand, recorded_settings, ['ring_mcp'], 1)
    try:
        wait(worker, lambda: not worker.engaged)
        message = worker.snapshot()[0]
        assert 'Servo 7 · Ring · Base flexion' in message
        assert all(reason in message for reason in reasons)
        assert serial.registers[7][40] == 0 and serial.registers[7][46] == 0
        path = limit_store_path(hand).with_name('commissioning_errors.jsonl')
        [report] = [json.loads(line) for line in path.read_text(encoding='utf-8').splitlines()]
        assert (report['motor'], report['joint'], report['alarm_code']) == (7, 'ring_mcp', code)
        assert (report['action'], report['register']) == ('joint_step', 56)
        assert report['last_valid_position_counts'] == position
        assert report['last_valid_voltage_v'] == 7.5
    finally:
        worker.close()


@pytest.mark.parametrize('position', [3643, 4000, 4095, 0, 500, 1191])
def test_wrist_cross_zero_interval_accepts_both_sides(position):
    arc = (3643, (1191 - 3643) % 4096)
    assert LegacyLimits.distance_to_limit(position, -1, arc) >= 0
    assert LegacyLimits.distance_to_limit(position, 1, arc) >= 0


def motion_with_torque_shift(position_after_prepare):
    port = SerialServo()
    bus = LegacyBus(port)
    limits = Mock(MARGIN=35)
    limits.arc_for.return_value = (1000, 2000)
    limits.distance_to_limit = LegacyLimits.distance_to_limit
    controller = StepController(bus, limits)
    prepare = controller.prepare
    def shifted(ids):
        prepare(ids)
        port.registers[13][56] = position_after_prepare
    controller.prepare = shifted
    return controller, port


def test_torque_engagement_displacement_is_not_commanded_reverse_motion():
    controller, port = motion_with_torque_shift(1990)
    try:
        controller.start([13], 1)
        assert controller.start_positions[13] == 1990
        assert controller.poll()
        assert controller.last_step[13] == 1
        assert controller.last_fault is None
    finally:
        controller.stop()


def test_limit_is_rechecked_after_torque_engagement():
    controller, port = motion_with_torque_shift(2980)
    try:
        controller.start([13], 1)
        assert not controller.active
        assert controller.limited == {13}
        assert not any(addr == 46 and value for _, addr, value in port.writes)
    finally:
        controller.stop()


def test_real_reverse_motion_stops_and_preserves_diagnostics():
    controller, port = motion_with_torque_shift(2000)
    try:
        controller.start([13], 1)
        port.registers[13][56] = 1990
        with pytest.raises(RuntimeError, match='command \\+1, encoder 2000 -> 1991'):
            controller.poll()
        assert port.registers[13][46] == 0
        assert not controller.active
        assert controller.last_fault['delta_counts'] == -9
        assert controller.last_fault['motor'] == 13
    finally:
        controller.stop()


@pytest.mark.parametrize('arc', [(3643, 1644), (1000, 1200), (0, 1500)])
def test_clamp_every_encoder_value_is_bounded_and_idempotent(arc):
    start, span = arc
    for position in range(4096):
        target = LegacyLimits.clamp_position(position, arc)
        assert 20 <= (target - start) % 4096 <= span - 20
        assert LegacyLimits.clamp_position(target, arc) == target
        if 20 <= (position - start) % 4096 <= span - 20:
            assert target == position


@pytest.mark.parametrize('position,target', [(990, 1020), (2210, 2180), (0, 1020), (3000, 2180)])
def test_clamp_uses_nearest_end_of_confirmed_arc(position, target):
    assert LegacyLimits.clamp_position(position, (1000, 1200)) == target


@pytest.mark.parametrize('position', [1195, 2047, 3639])
def test_wrist_outside_interval_blocks_outward_and_allows_retreat(position):
    serial = SerialServo()
    serial.registers[1][56] = position
    limits = Mock()
    limits.MARGIN = 35
    limits.arc_for.return_value = (3643, (1191 - 3643) % 4096)
    limits.distance_to_limit = LegacyLimits.distance_to_limit
    controller = StepController(LegacyBus(serial), limits)
    outward = -1 if position == 3639 else 1
    controller.start([1], outward)
    assert not serial.writes
    assert controller.limited == {1}
    controller.start([1], -outward)
    assert 1 in controller.active
    controller.stop()


@pytest.mark.parametrize('start,span', [(3643, 1644), (1000, 1200), (0, 1500)])
@pytest.mark.parametrize('overshoot', [1, 3, 50, 500])
@pytest.mark.parametrize('side', [-1, 1])
def test_small_endpoint_overshoot_blocks_outward_but_allows_retreat(start, span, overshoot, side):
    position = (start - overshoot if side < 0 else start + span + overshoot) % 4096
    serial = SerialServo()
    serial.registers[1][56] = position
    limits = Mock()
    limits.MARGIN = 35
    limits.arc_for.return_value = (start, span)
    limits.distance_to_limit = LegacyLimits.distance_to_limit
    controller = StepController(LegacyBus(serial), limits)
    controller.start([1], side)
    assert controller.limited == {1}
    assert not serial.writes
    controller.start([1], -side)
    assert 1 in controller.active
    assert not controller.limited
    controller.stop()


@pytest.mark.parametrize('sign', [-1, 1])
def test_limit_feedback_identifies_blocked_motor_and_clears_on_retreat(hand, recorded_settings, sign):
    serial = attach_serial(hand)
    limits = LegacyLimits(hand, recorded_settings)
    start, span = limits.arc_for(2, limits.directions)
    position = (start + (span - limits.MARGIN if sign > 0 else limits.MARGIN)) % 4096
    hand.motor_client._pos[2] = position * RAD_PER_COUNT
    worker = LegacyJogWorker(hand, recorded_settings, ['index_pip', 'index_mcp'], sign)
    try:
        wait(worker, lambda: worker.snapshot()[1])
        rows = worker.snapshot()[2]
        assert rows['index_pip']['limit_direction'] == sign
        assert rows['index_mcp']['limit_direction'] is None
        assert rows['index_pip']['position_counts'] == position
        assert not any(mid == 2 and address == 46 and value for mid, address, value in serial.writes)
        assert worker.step(sign)
        wait(worker, lambda: worker.snapshot()[1])
        assert worker.snapshot()[2]['index_pip']['limit_direction'] == sign
        assert worker.step(-sign)
        wait(worker, lambda: worker.snapshot()[1])
        rows = worker.snapshot()[2]
        assert rows['index_pip']['limit_direction'] is None
        assert (position - rows['index_pip']['position_counts']) * sign >= 11
    finally:
        worker.close()


def test_hold_reports_limit_hit_after_moving_and_stops_the_motor(hand, recorded_settings):
    serial = attach_serial(hand)
    limits = LegacyLimits(hand, recorded_settings)
    start, span = limits.arc_for(2, limits.directions)
    boundary = (start + span - limits.MARGIN) % 4096
    hand.motor_client._pos[2] = (boundary - 30) * RAD_PER_COUNT
    worker = LegacyJogWorker(hand, recorded_settings, ['index_pip'])
    try:
        wait(worker, lambda: worker.snapshot()[1])
        assert worker.hold(1)
        wait(worker, lambda: worker.snapshot()[2].get('index_pip', {}).get('limit_direction') == 1)
        assert worker.snapshot()[2]['index_pip']['position_counts'] >= boundary
        assert serial.registers[2][46] == 0
        worker.halt()
        wait(worker, lambda: worker.snapshot()[1])
        assert worker.snapshot()[2]['index_pip']['limit_direction'] == 1
    finally:
        worker.close()


def test_duplicate_endpoint_labels_explain_why_calibration_is_incomplete(hand, recorded_settings):
    attach_serial(hand)
    worker = LegacyMarkWorker(LegacyMarkSession(hand, 'index_pip', (0, 4095), None, True, recorded_settings))
    try:
        wait(worker, lambda: worker.snapshot()[1])
        worker.submit('mark', ('lower', 'Index tip', 'Fold', '', None))
        wait(worker, lambda: worker.snapshot()[1])
        hand.motor_client._pos[2] = 2500 * RAD_PER_COUNT
        worker.submit('mark', ('upper', 'Index tip', 'Fold', '', None))
        wait(worker, lambda: not worker.engaged)
        assert 'same direction label' in worker.snapshot()[0]
        assert set(read_limit_store(hand)['motors']['2']['pending_endpoints']) == {'lower', 'upper'}
        assert not LegacyLimits(hand, recorded_settings).ready(2)
    finally:
        worker.close()


@pytest.mark.parametrize('mode,confirmed', [(0, False), (1, False), (1, True)])
def test_controller_matches_original_operations_for_tap_hold_and_stop(hand, recorded_settings, mode, confirmed):
    original = Path(r'C:\Users\Caden\Desktop\robo test\test.py')
    if not original.exists():
        pytest.skip('Original operator script is only present on the hardware workstation')
    tree = ast.parse(original.read_text(encoding='utf-8-sig'))
    controller = next(n for n in tree.body if isinstance(n, ast.ClassDef) and n.name == 'StepController')
    delta = next(n for n in tree.body if isinstance(n, ast.FunctionDef) and n.name == 'position_delta')
    limits = LegacyLimits(hand, recorded_settings)
    traces = []
    for extracted in (False, True):
        port = SerialServo()
        port.registers[2][33] = port.registers[9][33] = mode
        port.registers[9][56] = 3266
        bus = LegacyBus(port)
        if extracted:
            engine = StepController(bus, limits)
        else:
            namespace = dict(time=time, joint_motion=limits, SPEED=60, STEP_TIMEOUT=2.0,
                             COUNTS_PER_TURN=4096, VOLTAGE=62, ACCELERATION=41, ACC=30, TORQUE=40)
            namespace.update({name: getattr(bus, name) for name in ('read_byte', 'set_mode', 'write_byte', 'sync_speed', 'verify_byte', 'read_position')})
            exec(compile(ast.Module(body=[copy.deepcopy(delta), copy.deepcopy(controller)], type_ignores=[]), str(original), 'exec'), namespace)
            engine = namespace['StepController']()
        if confirmed:
            engine.directions = {2: 'Outward', 9: 'Outward'}
        engine.start([2, 9], 1)
        for _ in range(12):
            engine.poll()
        engine.halt()
        engine.start([2, 9], -1, continuous=True, speed=180)
        for _ in range(12):
            engine.poll()
        engine.halt()
        engine.stop()
        traces.append((port.writes, port.registers, engine.last_step))
    assert traces[0] == traces[1]
    assert all(address not in (42, 48) for _, address, _ in traces[0][0])


def test_legacy_motor_14_keeps_original_up_down_correction(hand, recorded_settings):
    direction_path(hand).unlink()
    limits = LegacyLimits(hand, recorded_settings)
    assert 14 not in limits.directions
    assert limits.endpoints[14] == {'Down': 2897, 'Up': 3485}
    assert not limits.ready(14)


def test_frontend_worker_moves_index_and_middle_together_without_new_gates(hand, recorded_settings):
    serial = attach_serial(hand)
    confirm_direction(hand, 9, recorded_endpoints(hand, 'middle_pip', recorded_settings), 'Outward')
    hand.motor_client._pos[9] = 3266 * RAD_PER_COUNT
    hand.motor_client.prepare_manual_velocity = Mock(side_effect=AssertionError('New initialization must not run'))
    hand.motor_client.write_manual_velocity = Mock(side_effect=AssertionError('New motion path must not run'))
    hand.motor_client.read_commissioning_feedback = Mock(side_effect=AssertionError('New preflight must not run'))
    worker = LegacyJogWorker(hand, recorded_settings, ['index_pip', 'middle_pip'], 1)
    try:
        wait(worker, lambda: worker.snapshot()[1])
        assert worker.snapshot()[2]['middle_pip']['position_counts'] >= 3277
        assert worker.snapshot()[2]['index_pip']['position_counts'] >= 2011
        assert serial.registers[2][40] == serial.registers[9][40] == 1
        assert worker.hold(1)
        wait(worker, lambda: worker.snapshot()[2]['middle_pip']['position_counts'] > 3310)
        worker.halt()
        wait(worker, lambda: worker.snapshot()[1])
        assert serial.registers[9][46] == 0
        assert serial.registers[9][40] == 1
    finally:
        worker.close()
    assert serial.registers[2][40] == serial.registers[9][40] == 0


def test_legacy_marking_page_uses_same_engine_and_keeps_records(hand, recorded_settings):
    attach_serial(hand)
    direction_path(hand).unlink()
    session = LegacyMarkSession(hand, 'middle_pip', (0, 4095), None, True, recorded_settings)
    worker = LegacyMarkWorker(session)
    try:
        assert worker.submit('step', 1)
        wait(worker, lambda: worker.snapshot()[1])
        assert worker.submit('mark', ('upper', 'Middle tip', 'Inward', '', None))
        wait(worker, lambda: 'Limit mark saved' in worker.snapshot()[0])
        assert recorded_settings.with_name('servo_records.txt').exists()
        text = recorded_settings.with_name('servo_records.txt').read_text()
        assert 'ID=9' in text and 'Middle tip' in text
    finally:
        worker.close()


def test_unknown_direction_matches_old_no_interval_behavior(hand, recorded_settings):
    direction_path(hand).unlink()
    limits = LegacyLimits(hand, recorded_settings)
    assert limits.arc_for(9, limits.directions) is None
    limits.directions[9] = 'Outward'
    arc = limits.arc_for(9, limits.directions)
    assert arc == (2358, 1789)
    assert limits.distance_to_limit(3266, 1, arc) > 35


def test_legacy_wrist_is_not_silently_enabled(hand, recorded_settings):
    with pytest.raises(ValueError, match='Motor 1: direction or limits unconfirmed'):
        LegacyJogWorker(hand, recorded_settings, ['wrist'], 1)


def test_unconfirmed_group_is_rejected_before_any_serial_write(hand, recorded_settings):
    serial = attach_serial(hand)
    direction_path(hand).unlink()
    with pytest.raises(ValueError, match='Motor 2, 9: direction or limits unconfirmed'):
        LegacyJogWorker(hand, recorded_settings, ['index_pip', 'middle_pip'], 1)
    assert serial.writes == []


@pytest.mark.parametrize('joint,mid', [('middle_pip', 9), ('wrist', 1)])
def test_two_marks_unlock_control_using_same_old_engine(hand, recorded_settings, joint, mid):
    attach_serial(hand)
    direction_path(hand).unlink()
    worker = LegacyMarkWorker(LegacyMarkSession(hand, joint, (0, 4095), None, True, recorded_settings))
    try:
        assert worker.submit('step', 1)
        wait(worker, lambda: worker.snapshot()[1])
        assert worker.controller.__class__ is StepController
        hand.motor_client._pos[mid] = 1000 * RAD_PER_COUNT
        assert worker.submit('mark', ('lower', joint, 'Extend', '', None))
        wait(worker, lambda: worker.snapshot()[1])
        assert not LegacyLimits(hand, recorded_settings).ready(mid)
        with pytest.raises(ValueError, match='unconfirmed'):
            LegacyJogWorker(hand, recorded_settings, [joint], 1)
        hand.motor_client._pos[mid] = 2000 * RAD_PER_COUNT
        assert worker.submit('mark', ('upper', joint, 'Fold', '', None))
        wait(worker, lambda: worker.snapshot()[1])
        assert LegacyLimits(hand, recorded_settings).ready(mid)
    finally:
        worker.close()
    hand.motor_client._pos[mid] = 1500 * RAD_PER_COUNT
    normal = LegacyJogWorker(hand, recorded_settings, [joint], 1)
    try:
        wait(normal, lambda: normal.snapshot()[1])
        assert normal.snapshot()[2][joint]['position_counts'] >= 1511
    finally:
        normal.close()


def test_wrist_marks_over_half_turn_remain_locked(hand, recorded_settings):
    attach_serial(hand)
    worker = LegacyMarkWorker(LegacyMarkSession(hand, 'wrist', (0, 4095), None, True, recorded_settings))
    try:
        for side, position, direction in [('lower', 500, 'Clockwise'), ('upper', 3000, 'Counterclockwise')]:
            hand.motor_client._pos[1] = position * RAD_PER_COUNT
            assert worker.submit('mark', (side, 'Wrist', direction, '', None))
            wait(worker, lambda: worker.snapshot()[1] or not worker.engaged)
        assert 'exceed 180 degrees' in worker.snapshot()[0]
        assert read_limit_store(hand)['motors']['1']['pending_endpoints']
        assert not LegacyLimits(hand, recorded_settings).ready(1)
    finally:
        worker.close()


def test_wrist_calibration_half_turn_envelope_tracks_zero_crossing(hand, recorded_settings):
    from orca_core.legacy_control import ObservedBus, CalibrationLimits
    serial = SerialServo()
    serial.registers[1][56] = 4090
    bus = ObservedBus(serial)
    limits = CalibrationLimits(hand, recorded_settings, bus)
    bus.read_position(1)
    serial.registers[1][56] = 20
    bus.read_position(1)
    assert bus.wrist_max - bus.wrist_min == 26
    limits.motion_sign = 1
    assert limits.arc_for(1, {}) == (4090, 2048)
    limits.motion_sign = -1
    assert limits.arc_for(1, {}) == (2068, 2048)
