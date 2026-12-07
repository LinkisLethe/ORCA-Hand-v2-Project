"""Manual capture must never prompt through an unconfirmed torque release."""
import copy
from pathlib import Path
import shutil

import pytest

from orca_core.hardware_hand import MockOrcaHand
from orca_core.maintenance.calibration_routine import run_calibration


@pytest.fixture
def hand(tmp_path):
    source = Path(__file__).resolve().parents[1] / 'orca_core/models/v2/orcahand-right/config.yaml'
    shutil.copyfile(source, tmp_path / 'config.yaml')
    value = MockOrcaHand(config_path=str(tmp_path / 'config.yaml'))
    success, message = value.connect()
    assert success, message
    try:
        yield value
    finally:
        value.disconnect()


@pytest.mark.parametrize('failing_call', [1, 2], ids=['run-start', 'before-first-prompt'])
@pytest.mark.parametrize('failure', ['unacknowledged', 'exception'])
def test_manual_release_failure_aborts_before_prompt_or_persistence(
    hand, tmp_path, monkeypatch, failing_call, failure
):
    motor_id = hand.config.joint_to_motor_map['index_mcp']
    before = copy.deepcopy(hand.calibration)
    calibration_file = tmp_path / 'calibration.yaml'
    previous_contents = b'operator_note: preserve-existing-file\n'
    calibration_file.write_bytes(previous_contents)
    prompts, events, calls = [], [], []
    original_disable = hand.disable_torque
    hand.enable_torque()

    def disable(motor_ids=None):
        calls.append(motor_ids)
        if len(calls) == failing_call:
            if failure == 'exception':
                raise OSError('simulated torque-disable communication failure')
            return [motor_id]
        return original_disable(motor_ids)

    monkeypatch.setattr(hand, 'disable_torque', disable)
    expected = OSError if failure == 'exception' else RuntimeError
    with pytest.raises(expected, match='communication failure|confirmed torque-off'):
        run_calibration(
            hand, joints=['index_mcp'], manual=True, persist=True,
            prompt_callback=lambda request: prompts.append(request) or 'record',
            progress_callback=events.append,
        )

    assert not prompts
    assert not any(event['event'] in ('manual_capture_started', 'limit_recorded', 'joint_calibrated')
                   for event in events)
    assert hand.calibration == before
    assert calibration_file.read_bytes() == previous_contents
    # Abnormal exits still run the usual cleanup and retry torque release.
    assert len(calls) == failing_call + 1
    if failure == 'unacknowledged':
        errors = [event for event in events if event['event'] == 'torque_release_failed']
        assert len(errors) == 1
        assert errors[0]['motor'] == motor_id
