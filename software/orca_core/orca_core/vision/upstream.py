"""Private pipe receiver for the isolated upstream teleop process."""
import base64
import copy
import io
import json
import math
import os
from pathlib import Path
import subprocess
import sys
import threading
import uuid

from .tracking import Frame, map_angles, validated_landmarks
from ..utils.timing import monotonic
from ..utils.process_lifetime import contain_process_tree


FINGER_JOINTS = frozenset({'thumb_cmc', 'thumb_abd', 'thumb_mcp', 'thumb_dip'} |
                        {f'{finger}_{joint}' for finger in ('index', 'middle', 'ring', 'pinky')
                         for joint in ('abd', 'mcp', 'pip')})
MAX_PACKET = 1_000_000


class PacketDecoder:
    """Reject wrong sessions, replays, stale captures and invalid joint sets."""
    def __init__(self, session, side, settings):
        self.session, self.side, self.settings = session, side, settings
        self.sequence = -1

    def decode(self, packet, now=None):
        now = monotonic() if now is None else now
        if packet.get('protocol') != 1 or packet.get('session') != self.session:
            raise ValueError('Upstream protocol or session mismatch')
        if packet.get('kind') == 'status':
            return None, str(packet.get('message', ''))[:500]
        if packet.get('kind') != 'frame':
            raise ValueError('Unknown upstream packet type')
        seq = packet.get('sequence')
        if type(seq) is not int or seq <= self.sequence:
            raise ValueError('Upstream sequence is duplicated or out of order')
        self.sequence = seq
        stamp = packet.get('captured_s')
        if isinstance(stamp, bool) or not isinstance(stamp, (int, float)) or not math.isfinite(stamp):
            raise ValueError('Invalid upstream capture timestamp')
        if not 0 <= now - stamp <= self.settings['frame_timeout_s']:
            return None, 'Upstream latency too high; stale targets rejected'
        if packet.get('side') != self.side or packet.get('unit') != 'deg':
            raise ValueError('Upstream handedness or angle units mismatch')
        confidence = packet.get('confidence')
        if isinstance(confidence, bool) or not isinstance(confidence, (int, float)) or not math.isfinite(confidence) or not 0 <= confidence <= 1:
            raise ValueError('Invalid upstream confidence')
        targets = packet.get('targets')
        if targets is not None:
            if not isinstance(targets, dict) or set(targets) != FINGER_JOINTS:
                raise ValueError('Upstream joint set mismatch; expected 16 finger joints')
            if any(isinstance(v, bool) or not isinstance(v, (int, float)) or not math.isfinite(v) or abs(v) > 360
                   for v in targets.values()):
                raise ValueError('Upstream contains invalid joint angles')
            if confidence < self.settings['min_confidence']:
                targets = None
            elif self.settings.get('source') == 'upstream':
                targets = map_angles(targets, self.settings)
        rgb = None
        encoded = packet.get('jpeg')
        if encoded:
            from PIL import Image
            import numpy as np
            data = base64.b64decode(encoded, validate=True)
            if len(data) > 500_000:
                raise ValueError('Upstream image is too large')
            with Image.open(io.BytesIO(data)) as image:
                if image.width > 640 or image.height > 480:
                    raise ValueError('Upstream image dimensions mismatch')
                rgb = np.array(image.convert('RGB'))
        message = str(packet.get('message', 'Upstream retargeting running'))[:500]
        world, image_points = None, None
        if confidence >= self.settings['min_confidence']:
            world, image_points = validated_landmarks(
                packet.get('world_landmarks'), packet.get('image_landmarks'))
        from .pretrained_gestures import validated_gesture
        gesture, gesture_score = validated_gesture(packet.get('gesture'), packet.get('gesture_score')) if world is not None else (None, 0.0)
        processing_ms = packet.get('processing_ms')
        if type(processing_ms) not in (int, float) or not math.isfinite(processing_ms) or processing_ms < 0:
            processing_ms = None
        timings = packet.get('timings_ms')
        timings = ({key: float(value) for key, value in timings.items()
                    if key in ('inference', 'retarget', 'result_wait', 'preview')
                    and type(value) in (int, float) and math.isfinite(value) and value >= 0}
                   if isinstance(timings, dict) else None)
        return Frame(seq, stamp, rgb, targets, self.side, confidence, message,
                     world, image_points, gesture, gesture_score, processing_ms, timings), message


class UpstreamTracker:
    def __init__(self, settings, config_path):
        self.config_path = Path(config_path).resolve()
        self.config = json.loads(self.config_path.read_text(encoding='utf-8'))
        self.settings = copy.deepcopy(settings)
        self.settings['source'] = 'upstream'
        # Upstream already outputs calibrated joint coordinates in degrees.
        # Local hand ROM and motor limits remain authoritative for actuation.
        adjustments = self.config.get('joint_adjustments', {})
        if not isinstance(adjustments, dict) or not set(adjustments) <= FINGER_JOINTS:
            raise ValueError('Upstream adjustments contain unknown joints')
        mappings = {}
        for joint in sorted(FINGER_JOINTS):
            entry = dict(gain=1.0, offset_deg=0.0, min_deg=-180.0, max_deg=180.0)
            update = adjustments.get(joint, {})
            if not isinstance(update, dict) or not set(update) <= set(entry):
                raise ValueError(f'{joint} has invalid adjustment fields')
            entry.update(update)
            if any(isinstance(v, bool) or not isinstance(v, (int, float)) or not math.isfinite(v) for v in entry.values()):
                raise ValueError(f'{joint} has invalid adjustment values')
            if entry['gain'] == 0 or entry['min_deg'] >= entry['max_deg']:
                raise ValueError(f'{joint} has an invalid adjustment direction or range')
            mappings[joint] = entry
        self.settings['joint_mapping'] = mappings
        self._lock = threading.Lock()
        self._process = None
        self._thread = None
        self._frame = None
        self._status = 'Tracking offline / Independent Conda environment'
        self._stop = threading.Event()
        self._camera_requested = False
        self._camera_session = None
        self.log_path = self.config_path.parent / '.cache' / 'upstream_teleop.log'

    def snapshot(self):
        with self._lock:
            return self._frame, self._status

    @property
    def running(self):
        return self._camera_requested and self._alive()

    def _alive(self):
        return self._thread is not None and self._thread.is_alive()

    def preload(self):
        if not self._alive():
            self._launch(0, 'Right')

    def python_path(self):
        local = self.config_path.parent / 'orca_environment.local.json'
        value = json.loads(local.read_text(encoding='utf-8')) if local.is_file() else {}
        prefix = Path(value.get('teleop_conda_prefix', Path(sys.prefix).parent / self.config['conda_environment']))
        if not (prefix / 'conda-meta').is_dir() or prefix.resolve() == Path(sys.prefix).resolve():
            raise ValueError('Configure a separate orca_teleop Conda environment (teleop_conda_prefix)')
        executable = prefix / ('python.exe' if os.name == 'nt' else 'bin/python')
        if not executable.is_file():
            raise FileNotFoundError(f'Upstream Python executable missing: {executable}')
        return executable

    def start(self, index=0, side='Right'):
        if self.running:
            raise ValueError('Upstream process is still running or shutting down')
        if type(index) is not int or not 0 <= index <= 20 or side != 'Right':
            raise ValueError('Only the right hand is supported; select a valid camera index')
        if not self._alive():
            self._launch(index, side)
        with self._lock:
            self._camera_session = uuid.uuid4().hex
            self._frame, self._status = None, 'Opening camera / Models loaded or loading...'
            self._camera_requested = True
        try:
            self._process.stdin.write(f'camera {index} {self._camera_session}\n'.encode('ascii'))
            self._process.stdin.flush()
        except (OSError, ValueError):
            self.stop()
            raise

    def suspend(self):
        """Release the camera while retaining the expensive model process."""
        with self._lock:
            self._camera_requested = False
            self._camera_session = None
            self._frame, self._status = None, 'Camera stopped / Models retained'
        if self._alive():
            try:
                self._process.stdin.write(b'pause\n')
                self._process.stdin.flush()
            except (OSError, ValueError):
                self.stop()

    def _launch(self, index, side):
        executable = self.python_path()
        if not (self.config_path.parent / self.config['models'][side]['urdf']).is_file():
            raise FileNotFoundError('Upstream models incomplete; run scripts/setup_upstream_teleop.py')
        self._stop.clear()
        session = uuid.uuid4().hex
        decoder = PacketDecoder(session, side, self.settings)
        script = Path(__file__).resolve().parents[2] / 'scripts' / 'upstream_teleop_worker.py'
        command = [str(executable), '-I', '-X', 'utf8', '-u', str(script), '--settings', str(self.config_path),
                   '--session', session, '--side', side, '--camera', str(index),
                   '--confidence', str(self.settings['min_confidence']), '--defer-camera']
        env = os.environ.copy()
        env.pop('PYTHONPATH', None)
        env.pop('PYTHONHOME', None)
        prefix = executable.parent
        env['PATH'] = os.pathsep.join(str(prefix / p) for p in ('', 'Library/bin', 'Scripts')) + os.pathsep + env.get('PATH', '')
        env['PYTHONUTF8'] = '1'
        # Contains children even when launched directly via python -m launcher.
        contain_process_tree()
        self.log_path.parent.mkdir(parents=True, exist_ok=True)
        with self.log_path.open('wb') as log:
            self._process = subprocess.Popen(command, cwd=executable.parent, env=env,
                                              stdin=subprocess.PIPE, stdout=subprocess.PIPE, stderr=log,
                                              creationflags=subprocess.CREATE_NO_WINDOW if os.name == 'nt' else 0)
        with self._lock:
            self._frame, self._status = None, 'Starting tracking and URDF retargeting...'
        self._thread = threading.Thread(target=self._read, args=(self._process, decoder), daemon=True,
                                        name='orca-upstream-receiver')
        self._thread.start()

    def _read(self, process, decoder):
        message = 'Upstream process exited'
        try:
            while not self._stop.is_set():
                line = process.stdout.readline(MAX_PACKET + 1)
                if not line:
                    break
                if len(line) > MAX_PACKET or not line.endswith(b'\n'):
                    raise ValueError('Upstream packet is oversized or incomplete')
                packet = json.loads(line)
                frame, message = decoder.decode(packet)
                with self._lock:
                    if (packet.get('kind') == 'frame' or 'camera_session' in packet) and (
                            not self._camera_requested or packet.get('camera_session') != self._camera_session):
                        continue
                    if packet.get('camera_closed'):
                        self._camera_requested = False
                    self._frame, self._status = frame, message
            if not self._stop.is_set():
                code = process.wait(timeout=3)
                message = f'{message} / Process exited ({code}); log: {self.log_path}'
        except Exception as exc:
            message = f'Upstream bridge stopped: {exc}'
        finally:
            with self._lock:
                self._frame, self._status = None, message
            if process.poll() is None:
                process.terminate()
            process.wait(timeout=5)
            process.stdout.close()
            process.stdin.close()
            self._camera_requested = False

    def stop(self):
        self._stop.set()
        with self._lock:
            self._frame, self._status = None, 'Upstream tracking stopped'
        process = self._process
        if process is not None and process.poll() is None:
            try:
                process.stdin.write(b'stop\n')
                process.stdin.flush()
                process.wait(timeout=2)
            except (OSError, ValueError, subprocess.TimeoutExpired):
                if process.poll() is None:
                    process.terminate()
                    process.wait(timeout=5)
        if self._thread:
            self._thread.join(timeout=5)
        self._camera_requested = False
        if self._alive():
            raise RuntimeError('Upstream receiver has not exited')


def create_tracker(settings, settings_path):
    backend = settings.get('tracker_backend', 'local')
    if backend == 'upstream':
        return UpstreamTracker(settings, Path(settings_path).resolve().parent / 'upstream_teleop.json')
    if backend != 'local':
        raise ValueError('Unknown tracking backend')
    from .tracking import CameraTracker
    return CameraTracker(settings)
