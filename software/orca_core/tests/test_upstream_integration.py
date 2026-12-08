"""Optional real-upstream smoke test with a public image, without a webcam/bus."""
import json
from pathlib import Path
import queue
import subprocess
import threading
import time

import pytest

from orca_core.vision.tracking import load_settings
from orca_core.vision.upstream import PacketDecoder, UpstreamTracker


ROOT = Path(__file__).resolve().parents[1]


@pytest.mark.parametrize('image_name,expected_gesture', [('woman_hands.jpg', None), ('thumb_up.jpg', 'Thumb_Up')])
def test_official_image_to_retargeted_angles_across_conda_boundary(tmp_path, image_name, expected_gesture):
    tracker = UpstreamTracker(load_settings(ROOT / 'vision_teleop.json'), ROOT / 'upstream_teleop.json')
    image = ROOT / '.cache/vision' / image_name
    try:
        python = tracker.python_path()
    except (ValueError, FileNotFoundError):
        pytest.skip('Separate upstream Conda environment unavailable')
    if not image.is_file():
        pytest.skip('Public integration image unavailable')
    command = [str(python), '-I', '-X', 'utf8', '-u', str(ROOT / 'scripts/upstream_teleop_worker.py'),
               '--settings', str(ROOT / 'upstream_teleop.json'), '--session', 'integration',
               '--image', str(image), '--frames', '40']
    log_path = tmp_path / 'upstream.log'
    with log_path.open('wb') as log:
        process = subprocess.Popen(command, cwd=python.parent, stdin=subprocess.PIPE,
                                   stdout=subprocess.PIPE, stderr=log)
    messages = queue.Queue()
    def read():
        for line in process.stdout:
            messages.put(line)
        messages.put(None)
    reader = threading.Thread(target=read, daemon=True)
    reader.start()
    parser = PacketDecoder('integration', 'Right', tracker.settings)
    frames, valid, ready = 0, [], None
    deadline = time.monotonic() + 60
    try:
        while time.monotonic() < deadline:
            line = messages.get(timeout=max(0.1, deadline - time.monotonic()))
            if line is None:
                break
            packet = json.loads(line)
            if 'versions' in packet:
                ready = packet
            sample, _ = parser.decode(packet)
            if packet['kind'] == 'frame':
                frames += 1
            if sample and sample.targets:
                valid.append(sample)
        process.wait(timeout=5)
        assert process.returncode == 0, log_path.read_text(encoding='utf-8')
        assert ready['versions']['orca_core'] == '0.14.0'
        assert Path(ready['prefix']).resolve() == python.parent.resolve()
        assert frames == 40
        if image_name == 'woman_hands.jpg':
            assert not valid, 'Two visible hands must pause single-hand following'
        else:
            assert valid, log_path.read_text(encoding='utf-8')
            assert len(valid[-1].targets) == 16
            assert valid[-1].rgb.shape[2] == 3
        if expected_gesture:
            assert any(sample.gesture == expected_gesture and sample.gesture_score >= .6 for sample in valid)
        print(f'Official upstream integration: {frames} frames, {len(valid)} fresh 16-joint targets')
    finally:
        if process.poll() is None:
            process.terminate()
        process.wait(timeout=5)
        reader.join(timeout=2)
        process.stdout.close()
        process.stdin.close()


def test_tracker_stop_closes_real_upstream_worker(monkeypatch):
    tracker = UpstreamTracker(load_settings(ROOT / 'vision_teleop.json'), ROOT / 'upstream_teleop.json')
    image = ROOT / '.cache/vision/thumb_up.jpg'
    try:
        tracker.python_path()
    except (ValueError, FileNotFoundError):
        pytest.skip('Separate upstream Conda environment unavailable')
    if not image.is_file():
        pytest.skip('Public integration image unavailable')
    original_popen = subprocess.Popen
    def image_process(command, **kwargs):
        return original_popen(command + ['--image', str(image), '--frames', '10000'], **kwargs)
    monkeypatch.setattr('orca_core.vision.upstream.subprocess.Popen', image_process)
    try:
        tracker.start(0, 'Right')
        deadline = time.monotonic() + 45
        while time.monotonic() < deadline:
            sample, _ = tracker.snapshot()
            if sample is not None and sample.targets:
                break
            if not tracker.running:
                break
            time.sleep(0.03)
        assert sample is not None and len(sample.targets or {}) == 16, tracker.snapshot()[1]
        process = tracker._process
        tracker.stop()
        assert process.poll() is not None
        assert not tracker.running
        assert tracker.snapshot()[0] is None
    finally:
        tracker.stop()
