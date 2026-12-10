import queue
import runpy
import threading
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
    worker.tracker = SimpleNamespace(snapshot=lambda: (object(), 'live'))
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
            with pytest.raises(ValueError, match='过期'):
                bridge.prepare_tracking(snapshot, lambda: False)
        assert not any(address == 46 and value for _, address, value in serial.writes)
    finally:
        bridge.stop()
