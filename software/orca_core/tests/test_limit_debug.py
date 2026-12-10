import json
from orca_core.utils.timing import monotonic
from pathlib import Path
from unittest.mock import Mock

import pytest

from orca_core.limit_debug import DebugSampler, LimitDebugSession, RAD_PER_COUNT
from orca_core.hardware.motor_factory import create_mock_motor_client


@pytest.fixture
def settings_path(tmp_path):
    root = Path(__file__).resolve().parents[1]
    path = tmp_path / 'servo_debug.json'
    settings = json.loads((root / 'servo_debug.json').read_text(encoding='utf-8'))
    settings['enabled'] = True  # Test setup must not depend on the user's saved toggle.
    path.write_text(json.dumps(settings), encoding='utf-8')
    (tmp_path / 'servo_limits.json').write_text((root / 'servo_limits.json').read_text(encoding='utf-8'), encoding='utf-8')
    return path


def sample(session, counts=3090, current=120, stamp=10, **kwargs):
    session.ingest(2, counts * RAD_PER_COUNT, 0.1, current, now=stamp, **kwargs)


def test_text_endpoints_are_default_references(settings_path):
    session = LimitDebugSession(settings_path, [2])
    assert session.enabled
    assert session.endpoints[2]['endpoints'][1]['single_turn_angle_deg'] == 272.109
    sample(session)
    assert session.pop_event()['reasons'] == ('Outward',)


def test_english_mark_saves_english_direction_and_reloads(settings_path):
    from orca_core.utils.record_labels import direction_label, joint_label
    session = LimitDebugSession(settings_path, [2])
    sample(session, counts=3050)
    result = session.mark_limit(2, 'Outward', 'Measured limit', now=10.1)
    assert result['reference_updated']
    assert result['direction'] == 'Outward'
    restored = LimitDebugSession(settings_path, [2])
    endpoint = restored.endpoints[2]['endpoints'][1]
    assert endpoint['position_counts'] == 3050
    assert direction_label(endpoint['direction']) == 'Outward'
    assert joint_label(restored.endpoints[2]['joint_description']) == 'Index tip'


def test_off_disables_events_records_and_persists_after_restart(settings_path):
    session = LimitDebugSession(settings_path, [2])
    sample(session)
    session.set_enabled(False)
    assert session.pop_event() is None
    sample(session, stamp=11)
    assert session.latest() == {}
    with pytest.raises(ValueError, match='Debug is off'):
        session.mark_limit(2, 'Outward', now=11)
    assert not session.records_path.exists()
    assert not LimitDebugSession(settings_path, [2]).enabled
    session.set_enabled(True)
    sample(session, stamp=12)
    assert session.pop_event() is not None


def test_popup_dedup_and_cooldown(settings_path):
    session = LimitDebugSession(settings_path, [2])
    sample(session)
    assert session.pop_event()
    sample(session, stamp=11)
    assert not session.pop_event()
    sample(session, counts=2200, stamp=12)
    sample(session, stamp=13)
    assert not session.pop_event()
    sample(session, counts=2200, stamp=21)
    sample(session, stamp=22)
    assert session.pop_event()


def test_mark_captures_click_time_current_history_and_overrides_only_matching_direction(settings_path):
    session = LimitDebugSession(settings_path, [2])
    baseline = (settings_path.parent / 'servo_limits.json').read_bytes()
    sample(session, current=100)
    event = session.pop_event()
    sample(session, counts=3050, current=200, stamp=10.2)
    record = session.mark_limit(2, 'Outward', 'Measured limit confirmed', now=10.3)
    assert event['sample']['current_ma'] == 100
    assert record['sample']['current_ma'] == 200
    assert record['statistics']['peak_abs_current_ma'] == 200
    assert record['statistics']['mean_abs_current_ma'] == 150
    assert record['reference_updated']
    stored = json.loads(session.records_path.read_text(encoding='utf-8').strip())
    assert stored['note'] == 'Measured limit confirmed'
    restored = LimitDebugSession(settings_path, [2])
    points = {p['direction']: p for p in restored.endpoints[2]['endpoints']}
    assert points['Inward']['position_counts'] == 1559
    assert points['Outward']['position_counts'] == 3050
    assert points['Outward']['current_at_mark_ma'] == 200
    assert points['Outward']['source'] == 'operator_mark'
    assert (settings_path.parent / 'servo_limits.json').read_bytes() == baseline


def test_repeated_marks_append_history_but_latest_reference_wins(settings_path):
    session = LimitDebugSession(settings_path, [2])
    for stamp, counts in [(10, 3050), (11, 3040)]:
        sample(session, counts=counts, stamp=stamp)
        session.mark_limit(2, 'Outward', now=stamp)
    assert len(session.records_path.read_text(encoding='utf-8').splitlines()) == 2
    restored = LimitDebugSession(settings_path, [2])
    assert restored.endpoints[2]['observed_max_counts'] == 3040


def test_legacy_references_are_loaded_and_new_marks_use_english(settings_path):
    from orca_core.utils.record_labels import _LEGACY_DIRECTIONS

    path = settings_path.parent / 'servo_limits.json'
    data = json.loads(path.read_text(encoding='utf-8'))
    for motor in data['motors']:
        for endpoint in motor['endpoints']:
            endpoint['direction'] = _LEGACY_DIRECTIONS.get(endpoint['direction'], endpoint['direction'])
    path.write_text(json.dumps(data), encoding='utf-8')
    session = LimitDebugSession(settings_path, [2])
    session.overrides_path.write_text(json.dumps({'2': {
        _LEGACY_DIRECTIONS['Outward']: {'position_counts': 3060, 'single_turn_angle_deg': 268.945}}}),
        encoding='utf-8')
    session = LimitDebugSession(settings_path, [2])
    assert session.endpoints[2]['observed_max_counts'] == 3060
    sample(session, counts=3050)
    assert session.mark_limit(2, 'Outward', now=10)['reference_updated']
    assert set(json.loads(session.overrides_path.read_text())['2']) == {'Outward'}
    assert LimitDebugSession(settings_path, [2]).endpoints[2]['observed_max_counts'] == 3050


def test_stale_or_invalid_feedback_cannot_be_marked(settings_path):
    session = LimitDebugSession(settings_path, [2])
    sample(session)
    with pytest.raises(ValueError, match='fresh feedback'):
        session.mark_limit(2, 'Outward', now=11)
    session.invalidate('serial timeout')
    with pytest.raises(ValueError, match='fresh feedback'):
        session.mark_limit(2, 'Outward', now=10.1)
    assert not session.records_path.exists()


def test_demo_is_separate_from_real_records_and_overrides(settings_path):
    demo = LimitDebugSession(settings_path, [2], demo=True)
    sample(demo, counts=3000)
    demo.mark_limit(2, 'Outward', now=10)
    real = LimitDebugSession(settings_path, [2])
    assert not real.records_path.exists()
    assert not real.overrides_path.exists()
    assert real.endpoints[2]['observed_max_counts'] == 3096
    assert json.loads(demo.records_path.read_text(encoding='utf-8'))['demo'] is True


def test_unspecified_direction_records_without_overriding(settings_path):
    session = LimitDebugSession(settings_path, [2])
    sample(session)
    record = session.mark_limit(2, '\u672a\u786e\u5b9a', now=10)
    assert not record['reference_updated']
    assert not session.overrides_path.exists()


def test_failed_override_write_does_not_hide_successful_log(settings_path, monkeypatch):
    session = LimitDebugSession(settings_path, [2])
    sample(session)
    monkeypatch.setattr(session, '_write_json_atomic', Mock(side_effect=OSError('disk error')))
    record = session.mark_limit(2, 'Outward', now=10)
    assert 'disk error' in record['reference_update_error']
    assert session.records_path.exists()
    assert session.endpoints[2]['observed_max_counts'] == 3096


def test_sampler_uses_feedback_time_and_never_sends_commands(settings_path):
    client = create_mock_motor_client('sts3215', [2], 'mock', 1_000_000)
    with client:
        session = LimitDebugSession(settings_path, [2])
        sampler = DebugSampler(client, session)
        client._pos[2] = 3090 * RAD_PER_COUNT
        client._cur[2] = 123
        sampler.sample_once()
        assert session.latest()[2]['monotonic_s'] == client.feedback_timestamps[2]
        assert not client._torque_enabled[2]
        record = session.mark_limit(2, 'Outward')
        assert record['sample']['current_ma'] == 123
        assert not client._load_detectors  # no guessed protection thresholds
        session.set_enabled(False)
        client.read_position_velocity_current = Mock(side_effect=AssertionError('should not read'))
        sampler.sample_once()
        client.read_position_velocity_current.assert_not_called()


def test_tk_window_popup_toggle_and_mark(settings_path):
    import tkinter as tk
    from orca_core.limit_debug_ui import LimitDebugWindow
    try:
        root = tk.Tk()
    except tk.TclError:
        pytest.skip('Tk display unavailable')
    root.withdraw()
    session = LimitDebugSession(settings_path, [2], demo=True)
    window = LimitDebugWindow(root, session)
    try:
        sample(session, stamp=monotonic())
        window.refresh()
        assert window.popup is not None
        assert root.grab_current() is None
        window._mark(2, 'Outward', 'GUI test')
        assert session.records_path.exists()
        assert window.popup is None
        window.enabled.set(False)
        window._toggle()
        assert not session.enabled
        assert not window.table.get_children()
    finally:
        window.close()
