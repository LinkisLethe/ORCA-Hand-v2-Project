import json
from pathlib import Path

import pytest

from tests.test_commissioning import hand, recorded_settings
from tests.test_legacy_vision import make_bridge
from orca_core.commissioning import limit_store_path
from orca_core.hardware.sts3215_client import RAD_PER_COUNT
from orca_core.vision.angle_sampling import AngleSamplingSession


@pytest.fixture
def sampling(hand, recorded_settings):
    _, _, serial = make_bridge(hand, recorded_settings)
    session = AngleSamplingSession(hand, recorded_settings)
    yield session, serial
    session.close()


def test_selection_and_capture_do_not_move_and_wrist_is_excluded(sampling):
    session, serial = sampling
    with pytest.raises(ValueError, match='wrist'):
        session.select('wrist')
    info = session.select('index_pip')
    assert info['motor'] == 2
    capture = session.capture()
    assert capture['joint'] == 'index_pip'
    assert not serial.writes


def test_only_selected_motor_moves_and_limits_are_preserved(sampling):
    session, serial = sampling
    path = limit_store_path(session.hand)
    before = path.read_bytes() if path.exists() else None
    session.select('index_pip')
    result = session.jog(1)
    assert result['stopped']
    assert serial.registers[2][46] == 0
    assert {mid for mid, _, _ in serial.writes} == {2}
    assert all(value in (0, 30) for _, address, value in serial.writes if address == 46)
    assert (path.read_bytes() if path.exists() else None) == before
    session.release()
    assert serial.registers[2][40] == 0


def test_record_requires_current_token_and_stores_estimate(sampling):
    session, _ = sampling
    session.select('index_pip')
    snap = session.capture()
    with pytest.raises(ValueError, match='token'):
        session.record('wrong', 35)
    result = session.record(snap['token'], 35)
    assert result['sample']['source'] == 'user_estimate'
    assert result['sample']['position_counts'] == snap['position_counts']
    assert result['sample']['accuracy'] == 'approximate'
    with pytest.raises(ValueError, match='Capture'):
        session.record(snap['token'], 35)


def test_movement_after_capture_rejects_record(sampling):
    session, _ = sampling
    session.select('index_pip')
    snap = session.capture()
    session.hand.motor_client._pos[2] += 20 * RAD_PER_COUNT
    with pytest.raises(ValueError, match='moved'):
        session.record(snap['token'], 35)
    assert not session.path.exists()


def test_release_invalidates_pending_estimate(sampling):
    session, _ = sampling
    session.select('index_pip')
    snap = session.capture()
    session.release()
    with pytest.raises(ValueError, match='Capture'):
        session.record(snap['token'], 35)


def test_export_keeps_verification_flags_and_records_limit_signature(sampling):
    session, _ = sampling
    root = session.settings_path.parent
    (root / 'model.urdf').write_text('<robot><joint name="right_index_pip" type="revolute"><limit lower="-0.3" upper="1.9"/></joint></robot>')
    path = root / 'vision_collision.json'
    path.write_text(json.dumps(dict(urdf='model.urdf', hardware_match_verified=False, joint_samples={}, clearance_m=.001)))
    session.select('index_pip')
    first = session.capture()
    session.record(first['token'], 30)
    session.hand.motor_client._pos[2] += 100 * RAD_PER_COUNT
    second = session.capture()
    session.record(second['token'], 25)
    assert session.export()['exported_joints'] == ['index_pip']
    config = json.loads(path.read_text())
    assert config['hardware_match_verified'] is False
    assert config['clearance_m'] == .001
    assert config['joint_samples']['index_pip'][0]['source'] == 'user_estimate'
    assert config['sample_limit_signatures']['index_pip']['motor'] == 2


def test_zero_motion_or_duplicate_angle_samples_do_not_export(sampling):
    session, _ = sampling
    root = session.settings_path.parent
    (root / 'model.urdf').write_text('<robot><joint name="right_index_pip" type="revolute"><limit lower="-0.3" upper="1.9"/></joint></robot>')
    path = root / 'vision_collision.json'
    path.write_text(json.dumps(dict(urdf='model.urdf', hardware_match_verified=False, joint_samples={})))
    before = path.read_bytes()
    session.select('index_pip')
    session.record(session.capture()['token'], 30)
    session.hand.motor_client._pos[2] += 100 * RAD_PER_COUNT
    session.record(session.capture()['token'], 30)
    with pytest.raises(ValueError, match='monotonic'):
        session.export()
    assert path.read_bytes() == before
