import copy
import json
import runpy
from types import SimpleNamespace
from pathlib import Path
from unittest.mock import Mock

import pytest

from orca_core.vision.upstream import FINGER_JOINTS, PacketDecoder, UpstreamTracker, create_tracker
from orca_core.vision.tracking import load_settings
from orca_core.vision.follow import FollowBridge
from tests.test_vision import hand, settings, frame


ROOT = Path(__file__).resolve().parents[1]


def packet():
    return dict(protocol=1, session='test-session', kind='frame', sequence=1, captured_s=10.0,
                side='Right', unit='deg', confidence=0.95,
                targets={joint: 20.0 for joint in FINGER_JOINTS})


def decoder():
    return PacketDecoder('test-session', 'Right', load_settings(ROOT / 'vision_teleop.json'))


def test_valid_upstream_frame_preserves_degrees_and_capture_age():
    sample, _ = decoder().decode(dict(packet(), processing_ms=24.5), now=10.1)
    assert sample.timestamp == 10.0
    assert sample.processing_ms == 24.5
    assert sample.targets == {joint: 20 for joint in FINGER_JOINTS}
    assert sample.side == 'Right'
    assert 'wrist' not in sample.targets
    assert sample.world_landmarks is None and sample.image_landmarks is None


def test_timing_breakdown_is_validated_without_changing_capture_age():
    sample, _ = decoder().decode(dict(packet(), timings_ms=dict(inference=20, retarget=18,
        preview=float('nan'), result_wait=-1, unrelated=100)), now=10.1)
    assert sample.timings_ms == dict(inference=20.0, retarget=18.0)
    assert sample.timestamp == 10.0


def test_selected_hand_landmarks_round_trip_in_mirrored_preview_coordinates():
    worker = runpy.run_path(str(ROOT / 'scripts/upstream_teleop_worker.py'))
    left = [SimpleNamespace(category_name='Left', score=0.99)]
    right = [SimpleNamespace(category_name='Right', score=0.9)]
    world = [SimpleNamespace(x=i / 1000, y=-i / 2000, z=i / 3000) for i in range(21)]
    image = [SimpleNamespace(x=0.2 + i / 100, y=0.3 + i / 100) for i in range(21)]
    result = SimpleNamespace(handedness=[left, right], hand_landmarks=[[], image],
                             hand_world_landmarks=[[], world], gestures=[
                                 [SimpleNamespace(category_name='Closed_Fist', score=.99)],
                                 [SimpleNamespace(category_name='Victory', score=.93)]])
    selected = worker['select_result'](result, 'right', 0.7)
    data = packet()
    data['world_landmarks'], data['image_landmarks'] = worker['gesture_landmarks'](selected)
    data['gesture'] = selected.gestures[0][0].category_name
    data['gesture_score'] = selected.gestures[0][0].score
    # Visual recognition remains available while retargeter scale calibrates.
    data['targets'] = None
    sample, _ = decoder().decode(json.loads(json.dumps(data)), now=10.1)
    assert sample.world_landmarks[20] == (0.02, -0.01, 20 / 3000)
    assert sample.gesture == 'Victory' and sample.gesture_score == .93
    assert sample.image_landmarks[0] == (0.8, 0.3)
    assert sample.image_landmarks[20] == pytest.approx((0.6, 0.5))
    world[20].x = 100
    assert sample.world_landmarks[20][0] == 0.02


@pytest.mark.parametrize('field,value', [
    ('world_landmarks', [[0, 0, 0]] * 20),
    ('world_landmarks', [[float('nan'), 0, 0]] * 21),
    ('world_landmarks', [[float('inf'), 0, 0]] * 21),
    ('world_landmarks', [['0', '0', '0']] * 21),
    ('image_landmarks', [[0, 0, 0]] * 21),
    ('image_landmarks', [[100, 0]] * 21),
    ('image_landmarks', None),
])
def test_bad_optional_landmarks_do_not_interrupt_valid_following(field, value):
    data = packet()
    data.update(world_landmarks=[[0.01, 0.02, 0.03]] * 21,
                image_landmarks=[[0.2, 0.3]] * 21)
    data[field] = value
    sample, _ = decoder().decode(data, now=10.1)
    assert sample.world_landmarks is None and sample.image_landmarks is None
    assert sample.targets == data['targets']


def test_low_confidence_clears_optional_landmarks_and_offscreen_points_are_preserved():
    data = packet()
    data.update(world_landmarks=[[0.01, 0.02, 0.03]] * 21,
                image_landmarks=[[-0.1, 1.05]] * 21)
    sample, _ = decoder().decode(data, now=10.1)
    assert sample.image_landmarks[0] == (-0.1, 1.05)
    data['confidence'] = 0.1
    sample, _ = decoder().decode(data, now=10.1)
    assert sample.world_landmarks is None and sample.image_landmarks is None


@pytest.mark.parametrize('gesture,score', [('None', .99), ('OK', .99), ('Victory', .2),
    ('Victory', float('nan')), ('Victory', True), ('Victory', 1.1), ([], .9)])
def test_unrecognized_or_invalid_gesture_does_not_block_joint_targets(gesture, score):
    data = packet()
    data.update(world_landmarks=[[.01, .02, .03]] * 21, image_landmarks=[[.2, .3]] * 21,
                gesture=gesture, gesture_score=score)
    sample, _ = decoder().decode(data, now=10.1)
    assert sample.gesture is None and sample.gesture_score == 0
    assert sample.targets == data['targets']


@pytest.mark.parametrize('field,value', [
    ('protocol', 2), ('session', 'other'), ('sequence', True), ('kind', 'command'),
    ('side', 'Left'), ('unit', 'rad'), ('confidence', float('nan')), ('confidence', True),
    ('captured_s', float('nan')), ('targets', {'index_mcp': 20}),
    ('targets', {joint: float('inf') for joint in FINGER_JOINTS}),
    ('targets', {joint: 400 for joint in FINGER_JOINTS}),
])
def test_invalid_upstream_data_is_rejected(field, value):
    data = packet()
    data[field] = value
    with pytest.raises(ValueError):
        decoder().decode(data, now=10.1)


def test_replayed_sequence_rejected_and_future_or_old_frames_are_not_retimed():
    parser = decoder()
    parser.decode(packet(), now=10.1)
    with pytest.raises(ValueError, match='sequence'):
        parser.decode(packet(), now=10.2)
    assert decoder().decode(packet(), now=12)[0] is None
    assert decoder().decode(packet(), now=9)[0] is None


def test_loss_low_confidence_and_status_invalidate_targets():
    data = packet()
    data['targets'] = None
    assert decoder().decode(data, now=10.1)[0].targets is None
    data = packet()
    data['confidence'] = 0.2
    assert decoder().decode(data, now=10.1)[0].targets is None
    assert decoder().decode(dict(protocol=1, session='test-session', kind='status', message='warming'))[0] is None


def test_default_tracker_is_separate_and_does_not_start_process():
    settings_path = ROOT / 'vision_teleop.json'
    original = load_settings(settings_path)
    before = copy.deepcopy(original)
    tracker = create_tracker(original, settings_path)
    assert isinstance(tracker, UpstreamTracker)
    assert not tracker.running
    assert tracker._process is None
    assert len(tracker.settings['joint_mapping']) == 16
    assert original == before
    assert tracker.settings['hardware']['confirmed'] is False


def test_upstream_wrong_hand_never_enables_hardware(hand, settings):
    settings['source'] = 'upstream'
    hand.config.type = 'left'
    with pytest.raises(ValueError, match='handedness'):
        FollowBridge(settings).arm(hand, frame())
    assert hand.events == []


def test_pipe_eof_clears_last_good_frame(tmp_path):
    tracker = UpstreamTracker(load_settings(ROOT / 'vision_teleop.json'), ROOT / 'upstream_teleop.json')
    tracker._frame = frame()
    process = Mock()
    process.stdout.readline.return_value = b''
    process.wait.return_value = 1
    process.poll.return_value = 1
    tracker._read(process, decoder())
    sample, status = tracker.snapshot()
    assert sample is None
    assert 'exited' in status
    process.stdout.close.assert_called_once()


def test_right_only_start_rejects_left_without_spawning():
    tracker = UpstreamTracker(load_settings(ROOT / 'vision_teleop.json'), ROOT / 'upstream_teleop.json')
    with pytest.raises(ValueError, match='right hand'):
        tracker.start(0, 'Left')
    assert tracker._process is None


def test_preload_does_not_request_camera_and_start_reuses_preloaded_process():
    tracker = UpstreamTracker(load_settings(ROOT / 'vision_teleop.json'), ROOT / 'upstream_teleop.json')
    process = Mock()
    def launch(index, side):
        tracker._process = process
        tracker._thread = Mock()
        tracker._thread.is_alive.return_value = True
    tracker._launch = Mock(side_effect=launch)
    tracker.preload()
    tracker.preload()
    assert not tracker.running
    process.stdin.write.assert_not_called()
    tracker.start(1)
    tracker._launch.assert_called_once_with(0, 'Right')
    process.stdin.write.assert_called_once_with(f'camera 1 {tracker._camera_session}\n'.encode('ascii'))
    assert tracker.running
    with pytest.raises(ValueError, match='running'):
        tracker.start(1)

    first_session = tracker._camera_session
    tracker._frame = frame()
    tracker.suspend()
    assert tracker.snapshot()[0] is None
    assert not tracker.running
    process.stdin.write.assert_called_with(b'pause\n')
    process.terminate.assert_not_called()
    tracker.start(2)
    assert tracker._camera_session != first_session
    assert tracker.running
    tracker._launch.assert_called_once()
    process.stdin.write.assert_called_with(f'camera 2 {tracker._camera_session}\n'.encode('ascii'))


def test_camera_failure_allows_retry_without_restarting_model_process():
    tracker = UpstreamTracker(load_settings(ROOT / 'vision_teleop.json'), ROOT / 'upstream_teleop.json')
    tracker._thread = Mock()
    tracker._thread.is_alive.return_value = True
    tracker._launch = Mock()
    process = tracker._process = Mock()
    process.poll.return_value = 0
    tracker.start(0)
    first_session = tracker._camera_session
    tracker._frame = frame()
    failed = dict(kind='status', camera_session=first_session, camera_closed=True)
    reads = []

    def read(_):
        if not reads:
            reads.append(True)
            return json.dumps(failed).encode() + b'\n'
        assert not tracker.running
        assert tracker.snapshot()[0] is None
        tracker.start(0)
        assert tracker.running
        assert tracker._camera_session != first_session
        assert tracker._process is process
        process.terminate.assert_not_called()
        tracker._launch.assert_not_called()
        return b''

    process.stdout.readline.side_effect = read
    parser = Mock()
    parser.decode.return_value = (None, 'Camera unavailable / Models retained')
    tracker._read(process, parser)
    assert process.stdin.write.call_count == 2
    assert 'bridge stopped' not in tracker.snapshot()[1].lower()


def test_official_adapter_selects_right_and_rejects_ambiguous_rights():
    select = runpy.run_path(str(ROOT / 'scripts/upstream_teleop_worker.py'))['select_result']
    left = [SimpleNamespace(category_name='Left', score=0.99)]
    right = [SimpleNamespace(category_name='Right', score=0.9)]
    result = SimpleNamespace(handedness=[left, right], hand_landmarks=['left', 'right'],
                             hand_world_landmarks=['left-world', 'right-world'])
    assert select(result, 'right', 0.7).hand_world_landmarks == ['right-world']
    result.handedness = [right, right]
    assert select(result, 'right', 0.7) is None
    result.handedness = [left, left]
    assert select(result, 'right', 0.7) is None


def test_single_hand_keeps_back_of_hand_label_flips_but_never_selects_two_hands():
    select = runpy.run_path(str(ROOT / 'scripts/upstream_teleop_worker.py'))['select_result']
    result = SimpleNamespace(handedness=[[SimpleNamespace(category_name='Left', score=.95)]],
                             hand_landmarks=['back'], hand_world_landmarks=['fresh-back'])
    assert select(result, 'right', .7, single_hand=True).hand_world_landmarks == ['fresh-back']
    result.handedness[0][0].category_name = 'Right'
    assert select(result, 'right', .7, single_hand=True).hand_world_landmarks == ['fresh-back']
    result.handedness *= 2
    assert select(result, 'right', .7, single_hand=True) is None
    result.handedness = []
    assert select(result, 'right', .7, single_hand=True) is None


def test_resume_ignores_inflight_frames_from_previous_camera_session():
    tracker = UpstreamTracker(load_settings(ROOT / 'vision_teleop.json'), ROOT / 'upstream_teleop.json')
    tracker._camera_requested = True
    tracker._camera_session = 'new-camera'
    process = Mock()
    process.poll.return_value = 0
    received = []
    packets = iter([
        dict(kind='frame', camera_session='old-camera'),
        dict(kind='frame', camera_session='new-camera'),
        dict(kind='status', camera_session='old-camera', camera_closed=True),
    ])
    def read(_):
        received.append((tracker.snapshot()[0], tracker.running))
        data = next(packets, None)
        return json.dumps(data).encode() + b'\n' if data else b''
    process.stdout.readline.side_effect = read
    parser = Mock()
    sample = frame()
    parser.decode.return_value = (sample, 'frame')
    tracker._thread = Mock()
    tracker._thread.is_alive.return_value = True
    tracker._read(process, parser)
    assert received == [(None, True), (None, True), (sample, True), (sample, True)]


def test_upstream_joint_adjustments_are_applied_before_local_rom_limits(tmp_path):
    config = json.loads((ROOT / 'upstream_teleop.json').read_text(encoding='utf-8'))
    config['joint_adjustments'] = {'index_mcp': {'gain': -1, 'offset_deg': 50, 'max_deg': 25}}
    path = tmp_path / 'upstream_teleop.json'
    path.write_text(json.dumps(config), encoding='utf-8')
    tracker = UpstreamTracker(load_settings(ROOT / 'vision_teleop.json'), path)
    sample, _ = PacketDecoder('test-session', 'Right', tracker.settings).decode(packet(), now=10.1)
    assert sample.targets['index_mcp'] == 25
    assert sample.targets['middle_mcp'] == 20
