"""Demonstration math and motor integration use simulated serial only."""
import copy
import json
from types import SimpleNamespace

import pytest

from tests.test_commissioning import hand, recorded_settings
from tests.test_legacy_vision import make_bridge, settings_for, frame, select_only
from orca_core.hardware.sts3215_client import RAD_PER_COUNT
from orca_core.vision.demonstration import (
    PoseSampler, DemonstrationMapping, context, ready_signatures, read_pose,
    load_store, save_store, make_record, build_demo_mappings, spread_overrides_from_poses,
)
from orca_core.vision.legacy_follow import build_mappings
from orca_core.legacy_control import LegacyLimits


def sampler_settings():
    return dict(joint_mapping={'index_pip': {}}, frame_timeout_s=.35, min_confidence=.7)


def visual(value, sequence, stamp):
    return SimpleNamespace(targets={'index_pip': value}, timestamp=stamp,
                           sequence=sequence, side='Right', confidence=.99)


def test_sampler_uses_unique_frames_median_and_stability():
    sampler = PoseSampler(sampler_settings(), 10)
    result = None
    for i in range(31):
        result = sampler.add(visual(20 + (i % 3 - 1), i, 10+i*.1), 10+i*.1)
    assert result['angles']['index_pip'] == 20
    assert result['frames'] == 31
    assert result['spreads']['index_pip'] == 2


def test_sampler_rejects_stale_duplicate_input_but_accepts_noisy_angles():
    sampler = PoseSampler(sampler_settings(), 10)
    with pytest.raises(ValueError, match='stale'):
        sampler.add(visual(20, 0, 9), 10)
    sampler = PoseSampler(sampler_settings(), 10)
    for i in range(30):
        sampler.add(visual(20, 0, 10+i*.1), 10+i*.1)
    with pytest.raises(ValueError, match='Not enough valid frames'):
        sampler.add(visual(20, 0, 13), 13)
    sampler = PoseSampler(sampler_settings(), 10)
    for i in range(30):
        sampler.add(visual(i, i, 10+i*.1), 10+i*.1)
    result = sampler.add(visual(30, 30, 13), 13)
    assert result['angles']['index_pip'] == 15
    assert result['spreads']['index_pip'] == pytest.approx(27)
    assert result['frames'] == 31
    assert result['noisy_joints'] == ['index_pip']


def test_stationary_eight_degree_jitter_is_accepted_without_hiding_raw_spread():
    sampler = PoseSampler(sampler_settings(), 10)
    for i in range(61):
        value = 60 + (-4.2, 0, 4.2, 0)[i % 4]
        result = sampler.add(visual(value, i, 10 + i * .05), 10 + i * .05)
    assert result['angles']['index_pip'] == pytest.approx(60)
    assert result['spreads']['index_pip'] == pytest.approx(8.4)
    assert result['drifts']['index_pip'] < 1


@pytest.mark.parametrize('motion', ['drift', 'step', 'return', 'large_jitter'])
def test_capture_reports_movement_and_large_noise_without_blocking(motion):
    sampler = PoseSampler(sampler_settings(), 10)
    def value(i):
        if motion == 'drift':
            return 20 + 8 * i / 60
        if motion == 'step':
            return 20 if i < 30 else 28
        if motion == 'return':
            return 28 if 20 <= i < 40 else 20
        return 20 + (-7, 0, 7, 0)[i % 4]
    for i in range(60):
        sampler.add(visual(value(i), i, 10 + i * .05), 10 + i * .05)
    result = sampler.add(visual(value(60), 60, 13), 13)
    assert result['noisy_joints'] == ['index_pip']
    if motion != 'large_jitter':
        assert result['spreads']['index_pip'] < 10
        assert result['drifts']['index_pip'] > 4


def test_capture_does_not_block_on_uneven_frame_rate():
    sampler = PoseSampler(sampler_settings(), 10)
    for i in range(20):
        stamp = 10 + i * .04
        sampler.add(visual(20, i, stamp), stamp)
    result = sampler.add(visual(20, 21, 13), 13)
    assert result['angles']['index_pip'] == 20
    assert result['drifts']['index_pip'] == 0


@pytest.mark.parametrize('reverse', [False, True])
def test_interpolation_wraps_and_clamps_to_demonstration_range(reverse):
    sig = dict(motor=2, start=3500, span=1500)
    positions = [3600, 4000, 400]
    if reverse:
        positions.reverse()
    mapping = DemonstrationMapping(sig, list(zip([10, 40, 70], positions)))
    assert mapping.offset(25) == pytest.approx((mapping.offset(10)+mapping.offset(40))/2)
    assert mapping.offset(-100) == mapping.offset(10)
    assert mapping.offset(999) == mapping.offset(70)
    for angle, position in zip([10, 40, 70], positions):
        assert mapping.angle(position) == pytest.approx(angle)
    assert all(20 <= mapping.offset(a) <= 1480 for a in range(-100, 200))


@pytest.mark.parametrize('pairs, message', [
    ([(10, 1100)], 'two'),
    ([(10, 1100), (11, 1400)], 'conflicting motor positions'),
    ([(10, 1100), (40, 1400), (70, 1300)], 'directions conflict'),
    ([(10, 1100), (40, 1100)], 'travel is insufficient'),
])
def test_invalid_mapping_is_not_extrapolated(pairs, message):
    with pytest.raises(ValueError, match=message):
        DemonstrationMapping(dict(motor=2, start=1000, span=1000), pairs)


def test_demo_mapping_clamps_old_out_of_range_records_and_feedback():
    mapping = DemonstrationMapping(dict(motor=2, start=4000, span=300), [(10, 3990), (70, 214)])
    assert mapping.offset(10) == 20
    assert mapping.offset(70) == 280
    assert mapping.angle(3990) == 10
    assert mapping.angle(214) == 70


def install_demo(hand, settings, path):
    sigs = ready_signatures(hand, settings, path)
    profile = context(hand, settings, path)
    poses = []
    for angle, position in [(10, 2800), (70, 1900)]:
        sample = dict(angles={'index_pip': angle}, spreads={'index_pip': 1.0}, frames=30)
        poses.append(make_record(str(angle), sample, {'index_pip': position}, sigs, profile))
    data = dict(version=1, enabled=True, poses=poses)
    save_store(path, data)
    return data


def test_spread_directions_use_only_selected_pose_pair_and_confirmed_signs(hand, recorded_settings):
    joints = ('index_abd', 'middle_abd', 'ring_abd', 'pinky_abd', 'thumb_abd')
    _, settings, serial = make_bridge(hand, recorded_settings, joints)
    # The legacy fixture migrates original thumb Left/Right labels to Up/Down.
    from orca_core.commissioning import recorded_endpoints
    from orca_core.manual_limits import confirm_direction
    thumb_points = copy.deepcopy(recorded_endpoints(hand, 'thumb_abd', recorded_settings))
    for point in thumb_points.values():
        point['direction'] = {'Left': 'Up', 'Right': 'Down'}.get(point['direction'], point['direction'])
    confirm_direction(hand, 14, thumb_points, thumb_points['upper']['direction'])
    sigs = ready_signatures(hand, settings, recorded_settings)
    profile = context(hand, settings, recorded_settings)
    poses = []
    for index, name in enumerate(('closed', 'open')):
        positions = {j: (sig['start'] + (sig['span'] - 35 if index else 35)) % 4096
                     for j, sig in sigs.items()}
        angles = {j: (20 * index if j != 'thumb_abd' else 20 * (1 - index)) for j in joints}
        poses.append(make_record(name, dict(angles=angles), positions, sigs, profile))
    unrelated = copy.deepcopy(poses[0])
    unrelated['name'] = 'old conflicting pose'
    unrelated['context'] = {}
    save_store(recorded_settings, dict(version=1, enabled=False, poses=poses + [unrelated]))
    overrides = spread_overrides_from_poses(hand, settings, recorded_settings, ['closed', 'open'])
    assert set(overrides) == set(joints)
    for joint, value in overrides.items():
        sig = sigs[joint]
        assert value['min_deg'] == 0 and value['max_deg'] == 20
        assert (value['direction_at_max'] == sig['positive']) == (joint != 'thumb_abd')
    assert not serial.writes
    poses[1]['joints'].pop('thumb_abd')
    save_store(recorded_settings, dict(version=1, enabled=False, poses=poses))
    with pytest.raises(ValueError, match='thumb_abd'):
        spread_overrides_from_poses(hand, settings, recorded_settings, ['closed', 'open'])


def test_demo_replaces_old_mapping_and_excludes_unrecorded_joints(hand, recorded_settings):
    bridge, settings, serial = make_bridge(hand, recorded_settings, ('index_pip', 'index_mcp'))
    install_demo(hand, settings, recorded_settings)
    _, maps, skipped = build_mappings(hand, settings, recorded_settings)
    assert set(maps) == {'index_pip'}
    assert 'index_mcp' in skipped
    assert (maps['index_pip'].start + maps['index_pip'].offset(40)) % 4096 == pytest.approx(2350)
    assert serial.writes == []


def test_changed_endpoint_or_source_rejects_demo(hand, recorded_settings):
    bridge, settings, serial = make_bridge(hand, recorded_settings)
    data = install_demo(hand, settings, recorded_settings)
    data['poses'][0]['joints']['index_pip']['signature']['span'] += 1
    save_store(recorded_settings, data)
    _, maps, skipped = build_mappings(hand, settings, recorded_settings)
    assert maps == {}
    assert 'Calibrate again' in skipped['index_pip']
    data['poses'][0]['context']['source'] = 'different'
    save_store(recorded_settings, data)
    with pytest.raises(ValueError, match='vision backend'):
        build_mappings(hand, settings, recorded_settings)
    assert serial.writes == []


def test_record_context_is_snapshot_not_live_settings(hand, recorded_settings):
    bridge, settings, serial = make_bridge(hand, recorded_settings)
    saved = context(hand, settings, recorded_settings)
    settings['joint_mapping']['index_pip']['offset_deg'] = 12
    assert saved['mapping']['index_pip']['offset_deg'] == 0


def test_read_pose_rejects_moving_motor_without_any_write(hand, recorded_settings, monkeypatch):
    bridge, settings, serial = make_bridge(hand, recorded_settings)
    hand.motor_client._pos[2] = 2200 * RAD_PER_COUNT
    sigs = ready_signatures(hand, settings, recorded_settings)
    def drift(_):
        hand.motor_client._pos[2] = 2250 * RAD_PER_COUNT
    monkeypatch.setattr('orca_core.vision.demonstration.time.sleep', drift)
    with pytest.raises(ValueError, match='still moving'):
        read_pose(hand, settings, recorded_settings, sigs)
    assert serial.writes == []


def test_acquisition_only_reads_positions_and_checks_saved_limits(hand, recorded_settings):
    bridge, settings, serial = make_bridge(hand, recorded_settings)
    hand.motor_client._pos[2] = 2200 * RAD_PER_COUNT
    sigs = ready_signatures(hand, settings, recorded_settings)
    assert read_pose(hand, settings, recorded_settings, sigs) == {'index_pip': 2200}
    assert serial.writes == []
    hand.motor_client._pos[2] = 1560 * RAD_PER_COUNT
    positions = read_pose(hand, settings, recorded_settings, sigs)
    assert positions == {'index_pip': 1560}
    record = make_record('edge', {'angles': {'index_pip': 20}}, positions, sigs, {})
    joint = record['joints']['index_pip']
    assert joint['observed_position'] == 1560
    assert joint['position'] == LegacyLimits.clamp_position(1560, (sigs['index_pip']['start'], sigs['index_pip']['span']))
    assert serial.writes == []


def test_demo_follow_uses_recorded_targets_configured_speed_and_stops_on_edit(hand, recorded_settings):
    from orca_core.motion_speed import save_action_speed
    bridge, settings, serial = make_bridge(hand, recorded_settings)
    save_action_speed(recorded_settings, 120)
    data = install_demo(hand, settings, recorded_settings)
    hand.motor_client._pos[2] = 2300 * RAD_PER_COUNT
    try:
        bridge.arm(hand, frame(settings, {'index_pip': 70}))
        assert serial.writes == []
        bridge.targets['index_pip'] = 70
        bridge.step(frame(settings, {'index_pip': 70}))
        assert bridge.feedback['index_pip']['target_counts'] == 1900
        assert serial.registers[2][46] & 32767 == 120
        assert set(mid for mid, _, _ in serial.writes) == {2}
        data['poses'].pop()
        save_store(recorded_settings, data)
        bridge.last_time -= 1
        with pytest.raises(ValueError, match='settings changed'):
            bridge.step(frame(settings))
    finally:
        bridge.stop()
    assert serial.registers[2][40] == 0


def test_demo_and_collision_modes_never_silently_replace_each_other(hand, recorded_settings, monkeypatch):
    bridge, settings, serial = make_bridge(hand, recorded_settings)
    install_demo(hand, settings, recorded_settings)
    monkeypatch.setattr('orca_core.vision.collision.readiness', lambda _: {'enabled': True})
    with pytest.raises(ValueError, match='cannot be enabled together'):
        bridge.arm(hand, frame(settings))
    assert serial.writes == []


def test_demonstration_ui_capture_manual_return_read_save_enable(hand, recorded_settings, monkeypatch):
    import tkinter as tk
    import time
    from unittest.mock import Mock
    from orca_core.utils.tk_theme import apply_theme
    from orca_core.vision.ui import VisionPage
    from orca_core.vision import demonstration_ui
    bridge, settings, serial = make_bridge(hand, recorded_settings)
    root = tk.Tk()
    root.withdraw()
    apply_theme(root, lambda x: x)
    tracker = SimpleNamespace(settings=settings, running=False, start=Mock(), stop=Mock(), suspend=Mock(),
                              snapshot=lambda: (None, 'test'))
    now = [100.0]
    monkeypatch.setattr(demonstration_ui, 'monotonic', lambda: now[0])
    page = VisionPage(root, recorded_settings, lambda: ('connected', '', hand), lambda x: x, tracker=tracker)
    page.pack()
    page.manual_callback = None
    demo = page.demonstration_page
    demo.manual_callback = page.release_hand
    page.notebook.select(demo)
    root.update()
    try:
        for angle, position in [(10, 2800), (70, 1900)]:
            demo.capture()
            assert demo.sampler is not None, demo.status.get()
            start = now[0]
            for i in range(31):
                now[0] = start + i*.1
                demo.tick(frame(settings, {'index_pip': angle}, sequence=i, stamp=now[0]))
            assert demo.sample is not None, demo.status.get()
            assert demo.sample['angles']['index_pip'] == angle
            demo.adjust()
            assert demo.sample is not None
            assert demo.positions is None
            page.on_show()
            hand.motor_client._pos[2] = position * RAD_PER_COUNT
            demo.read()
            timeout = time.monotonic() + 3
            while demo.reading and time.monotonic() < timeout:
                time.sleep(.01)
                demo.tick(None)
            assert demo.positions == {'index_pip': position}, demo.status.get()
            demo.name.set(f'pose {angle}')
            demo.save()
            assert demo.sample is None, demo.status.get()
            now[0] += 1
        assert len(load_store(recorded_settings)['poses']) == 2
        demo.set_mode(True)
        assert load_store(recorded_settings)['enabled'], demo.status.get()
        assert page.follower is None
        demo.capture()
        start = now[0]
        for i in range(31):
            now[0] = start + i * .1
            demo.tick(frame(settings, {'index_pip': float(i)}, sequence=i, stamp=now[0]))
        assert demo.sample is not None and demo.positions is None and demo.sampler is None
        assert demo.sample['spreads']['index_pip'] == 27
        assert 'You can save the pairing' in demo.status.get()
        assert demo.preview.get_children()
        assert str(demo.read_button['state']) == 'normal'
        hand.motor_client._pos[2] = 1560 * RAD_PER_COUNT
        demo.read()
        timeout = time.monotonic() + 3
        while demo.reading and time.monotonic() < timeout:
            time.sleep(.01)
            demo.tick(None)
        assert demo.positions is not None, demo.status.get()
        assert str(demo.save_button['state']) == 'normal'
        demo.name.set('noisy pose')
        demo.save()
        saved = load_store(recorded_settings)
        assert len(saved['poses']) == 3
        assert saved['poses'][-1]['visual']['spreads']['index_pip'] == 27
        saved_joint = saved['poses'][-1]['joints']['index_pip']
        assert saved_joint['observed_position'] == 1560
        assert saved_joint['position'] == 1579
        demo.records.selection_set(saved['poses'][-1]['id'])
        demo.delete()
        assert serial.writes == []
        demo.records.selection_set(demo.records.get_children()[0])
        demo.delete()
        assert load_store(recorded_settings)['enabled']  # no silent old-map fallback
        _, maps, _ = build_mappings(hand, settings, recorded_settings)
        assert maps == {}
    finally:
        page.close()
        root.destroy()


def test_visual_capture_does_not_cross_reconnect(hand, recorded_settings):
    import tkinter as tk
    from unittest.mock import Mock
    from orca_core.vision.ui import VisionPage
    from orca_core.utils.tk_theme import apply_theme
    bridge, settings, serial = make_bridge(hand, recorded_settings)
    root = tk.Tk()
    root.withdraw()
    apply_theme(root, lambda x: x)
    connection = ['connected', '', hand]
    tracker = SimpleNamespace(settings=settings, running=False, start=Mock(), stop=Mock(), suspend=Mock(),
                              snapshot=lambda: (None, 'test'))
    page = VisionPage(root, recorded_settings, lambda: connection, lambda x: x, tracker=tracker)
    try:
        demo = page.demonstration_page
        demo.capture()
        demo.sample = dict(angles={'index_pip': 20}, spreads={'index_pip': 1}, frames=30)
        demo.sampler = None
        connection[2] = Mock()
        demo.read()
        assert not demo.reading
        assert 'reconnecting' in demo.status.get()
        assert serial.writes == []
    finally:
        page.close()
        root.destroy()
