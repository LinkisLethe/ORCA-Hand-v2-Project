import queue
import runpy
import threading
import json
import time
from types import SimpleNamespace
from pathlib import Path
from unittest.mock import Mock

import pytest

from tests.test_commissioning import hand, recorded_settings
from tests.test_legacy_vision import frame, make_bridge
from orca_core.hardware.sts3215_client import RAD_PER_COUNT
from orca_core.motion_speed import save_action_speed
from orca_core.utils.timing import monotonic
from orca_core.vision.follow import FollowWorker
from orca_core.vision.ui import VisionPage


def test_active_follow_does_not_rebuild_mappings_on_ui_thread():
    # No other UI/configuration fields are needed while the worker owns control.
    view = SimpleNamespace(follower=SimpleNamespace(engaged=True))
    VisionPage.refresh_mappings(view)


def test_inference_proceeds_while_consumer_is_busy_and_discards_old_results():
    cls = runpy.run_path(str(Path(__file__).resolve().parents[1] /
                            'scripts/upstream_teleop_worker.py'))['LatestResultWorker']
    source = queue.Queue()
    produced = threading.Event()
    def produce():
        value = source.get(timeout=.01)
        if value == 4:
            produced.set()
        return value
    worker = cls(produce)
    try:
        for value in range(5):
            source.put(value)
        assert produced.wait(1)
        # The producer can finish all five results without the consumer doing
        # any IK work. Only the most recent result remains when it catches up.
        with worker._results.not_empty:
            assert worker._results.not_empty.wait_for(
                lambda: bool(worker._results.queue) and worker._results.queue[-1] == 4, 1)
        assert worker._results.qsize() == 1
        assert worker.get(timeout=.1) == 4
    finally:
        worker.close()


def test_inference_failure_is_not_hidden_by_a_previous_good_result():
    cls = runpy.run_path(str(Path(__file__).resolve().parents[1] /
                            'scripts/upstream_teleop_worker.py'))['LatestResultWorker']
    def fail():
        raise RuntimeError('inference failed')
    worker = cls(fail)
    worker._thread.join(1)
    with pytest.raises(RuntimeError, match='inference failed'):
        worker.get()
    worker.close()


def test_diagnostic_disk_stall_does_not_block_control_and_history_survives_stop(tmp_path, monkeypatch):
    from orca_core.vision.diagnostics import FollowDiagnostics
    from orca_core.commissioning import write_json_atomic
    entered, release = threading.Event(), threading.Event()
    def slow_write(path, record):
        entered.set()
        assert release.wait(2)
        write_json_atomic(path, record)
    monkeypatch.setattr('orca_core.vision.diagnostics.write_json_atomic', slow_write)
    path = tmp_path / 'vision_follow_live.json'
    writer = FollowDiagnostics(path)
    try:
        writer.submit(dict(sequence=0, phase='running', feedback={'thumb_dip': {'target_counts': 1478}}))
        assert entered.wait(1)
        for sequence in range(1, 1000):
            writer.submit(dict(sequence=sequence, phase='running'))
        writer.submit(dict(sequence=1000, phase='idle', feedback={}))
        assert writer._queue.qsize() <= 32
    finally:
        release.set()
        writer.close()
    records = [json.loads(line) for line in path.with_name('vision_follow_history.jsonl').read_text(encoding='utf-8').splitlines()]
    assert records[0]['feedback']['thumb_dip']['target_counts'] == 1478
    assert records[-1]['sequence'] == 1000
    assert json.loads(path.read_text(encoding='utf-8'))['phase'] == 'idle'


def test_slow_control_cycles_do_not_add_a_fixed_wait(monkeypatch):
    clock, waits = [0.0], []
    monkeypatch.setattr('orca_core.vision.follow.monotonic', lambda: clock[0])

    def wait(delay):
        waits.append(delay)
        clock[0] += delay
        return len(waits) > 3

    def step(frame):
        clock[0] += .020

    worker = FollowWorker.__new__(FollowWorker)
    worker.interval = .005
    worker._exit = SimpleNamespace(wait=wait)
    worker._stop = threading.Event()
    worker._requests = queue.Queue()
    worker._lock = threading.Lock()
    worker._check_ui_lease = Mock()
    worker.tracker = SimpleNamespace(snapshot=lambda: (SimpleNamespace(timestamp=clock[0]), 'live'))
    worker._tracking_paused = False
    worker.bridge = SimpleNamespace(active=True, step=step, stop=Mock())
    worker._run()
    assert waits == [0, 0, 0, 0]
    assert worker.loop_ms == pytest.approx(20)


def test_camera_keeps_latest_frame_while_consumer_is_busy():
    cls = runpy.run_path(str(Path(__file__).resolve().parents[1] /
                            'scripts/upstream_teleop_worker.py'))['LatestCapture']
    frames = queue.Queue()
    capture = Mock(read=lambda: frames.get(timeout=3))
    reader = cls(capture)
    try:
        for value in range(5):
            frames.put((True, value))
            with reader._condition:
                assert reader._condition.wait_for(
                    lambda: reader._latest is not None and reader._latest[1] == value, 1)
        stamp, value = reader.read_latest()
        assert value == 4 and stamp <= monotonic()
        frames.put((False, None))
        with reader._condition:
            assert reader._condition.wait_for(lambda: reader._error is not None, 1)
        with pytest.raises(RuntimeError, match='Camera read failed'):
            reader.read_latest()
    finally:
        reader.release()
    capture.release.assert_called_once()


def test_camera_first_frame_can_take_three_seconds():
    cls = runpy.run_path(str(Path(__file__).resolve().parents[1] /
                            'scripts/upstream_teleop_worker.py'))['LatestCapture']
    finish = threading.Event()
    reads = [0]
    def read():
        reads[0] += 1
        if reads[0] == 1:
            time.sleep(3)
            return True, 'first frame'
        finish.wait(5)
        return False, None
    capture = Mock(read=read)
    reader = cls(capture)
    try:
        _, value = reader.read_latest()
        assert value == 'first frame'
        assert reader._has_frame
        # A lack of subsequent frames still has a bounded wait.
        with pytest.raises(RuntimeError, match='timed out'):
            reader.read_latest(timeout=.01)
    finally:
        finish.set()
        reader.release()
    capture.release.assert_called_once()


def test_page_exit_cancels_first_frame_wait_without_waiting_for_startup_timeout():
    api = runpy.run_path(str(Path(__file__).resolve().parents[1] / 'scripts/upstream_teleop_worker.py'))
    finish = threading.Event()
    capture = Mock(read=lambda: (finish.wait(5), 'frame'))
    reader = api['LatestCapture'](capture)
    inference = api['LatestResultWorker'](reader.read_latest)
    try:
        reader.cancel()
        inference.close()
        assert not inference._thread.is_alive()
    finally:
        finish.set()
        reader.release()


def test_camera_startup_retries_empty_reads_before_first_frame():
    api = runpy.run_path(str(Path(__file__).resolve().parents[1] / 'scripts/upstream_teleop_worker.py'))
    frames = queue.Queue()
    capture = Mock(read=lambda: frames.get(timeout=2))
    reader = api['LatestCapture'](capture)
    try:
        frames.put((False, None))
        frames.put((False, None))
        frames.put((True, 'ready'))
        assert reader.read_latest()[1] == 'ready'
    finally:
        reader.cancel()
        frames.put((False, None))
        reader.release()
    capture.release.assert_called_once()


def test_camera_open_retries_transient_failure_and_releases_failed_handle():
    api = runpy.run_path(str(Path(__file__).resolve().parents[1] / 'scripts/upstream_teleop_worker.py'))
    failed = Mock(isOpened=lambda: False)
    ready = Mock(isOpened=lambda: True)
    cv2 = SimpleNamespace(VideoCapture=Mock(side_effect=[failed, ready]))
    assert api['open_camera'](cv2, 2, threading.Event()) is ready
    failed.release.assert_called_once()
    ready.release.assert_not_called()


def test_leaving_page_cancels_camera_open_retries():
    api = runpy.run_path(str(Path(__file__).resolve().parents[1] / 'scripts/upstream_teleop_worker.py'))
    failed = Mock(isOpened=lambda: False)
    cv2 = SimpleNamespace(VideoCapture=Mock(return_value=failed))
    superseded = Mock(side_effect=[False, True])
    assert api['open_camera'](cv2, 0, threading.Event(), superseded) is None
    cv2.VideoCapture.assert_called_once()
    failed.release.assert_called_once()


def test_follow_restores_speed_when_target_moves_away(hand, recorded_settings):
    bridge, settings, serial = make_bridge(hand, recorded_settings)
    save_action_speed(recorded_settings, 350)
    try:
        bridge.arm(hand, frame(settings))
        mapping = bridge.mappings['index_pip']
        position = (mapping.start + mapping.span // 2) % 4096
        hand.motor_client._pos[mapping.motor] = position * RAD_PER_COUNT
        bridge.targets['index_pip'] = mapping.angle((position + 30) % 4096)
        bridge.last_time = monotonic()
        bridge.step(frame(settings))
        assert serial.registers[mapping.motor][46] == 60
        bridge.targets['index_pip'] = mapping.angle((position + 250) % 4096)
        bridge.last_time = monotonic()
        bridge.step(frame(settings))
        assert serial.registers[mapping.motor][46] == 350
        # Approaching the target again still brakes.
        actual = round(hand.motor_client._pos[mapping.motor] / RAD_PER_COUNT)
        bridge.targets['index_pip'] = mapping.angle((actual + 30) % 4096)
        bridge.last_time = monotonic()
        bridge.step(frame(settings))
        assert serial.registers[mapping.motor][46] == 60
    finally:
        bridge.stop()


@pytest.mark.parametrize('fresh', [True, False])
def test_slow_encoder_startup_uses_fresh_frame_after_preparation(hand, recorded_settings, monkeypatch, fresh):
    bridge, settings, serial = make_bridge(hand, recorded_settings)
    clock = [monotonic()]
    monkeypatch.setattr('orca_core.vision.legacy_follow.monotonic', lambda: clock[0])
    initial = frame(settings, stamp=clock[0])
    from orca_core.legacy_control import ObservedBus
    original = ObservedBus.read_position

    def slow_read(bus, motor):
        clock[0] += .4
        return original(bus, motor)

    monkeypatch.setattr(ObservedBus, 'read_position', slow_read)
    try:
        bridge.arm(hand, initial)
        assert not any(address == 46 and value for _, address, value in serial.writes)
        snapshot = lambda: (frame(settings, stamp=clock[0]) if fresh else initial, 'live')
        if fresh:
            bridge.prepare_tracking(snapshot, lambda: False)
            assert bridge._frame.timestamp == clock[0]
        else:
            with pytest.raises(ValueError, match='stale'):
                bridge.prepare_tracking(snapshot, lambda: False)
        assert not any(address == 46 and value for _, address, value in serial.writes)
    finally:
        bridge.stop()
