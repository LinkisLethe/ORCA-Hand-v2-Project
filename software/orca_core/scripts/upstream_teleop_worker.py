"""Isolated upstream camera/retarget worker; stdout is a private JSON pipe.

Run with the upstream Conda interpreter and -I. This module never imports the
local fork and never creates a hardware sink or opens a serial port.
"""
import argparse
import base64
import contextlib
import importlib.metadata
import json
import os
from pathlib import Path
import queue
import sys
import threading
import time
from types import SimpleNamespace

CAMERA_STARTUP_TIMEOUT_S = 5.0
CAMERA_FRAME_TIMEOUT_S = 1.0


class CameraUnavailable(RuntimeError):
    """Camera failure that does not require discarding loaded models."""


def open_camera(cv2, index, stop, superseded=lambda: False):
    deadline = time.perf_counter() + CAMERA_STARTUP_TIMEOUT_S
    while not stop.is_set() and not superseded():
        capture = cv2.VideoCapture(index)
        if capture.isOpened():
            return capture
        capture.release()
        if time.perf_counter() >= deadline:
            return None
        stop.wait(.2)
    return None


class LatestCapture:
    """Drain camera frames while inference runs; never queue old images."""

    def __init__(self, capture):
        self.capture = capture
        self._condition = threading.Condition()
        self._stop = threading.Event()
        self._latest = None
        self._error = None
        self._has_frame = False
        self._thread = threading.Thread(target=self._run, daemon=True, name='latest-camera')
        self._thread.start()

    def _run(self):
        deadline = time.perf_counter() + CAMERA_STARTUP_TIMEOUT_S
        received = False
        try:
            while not self._stop.is_set():
                # Keep the pre-read timestamp: driver wait must count as age.
                captured = time.perf_counter()
                ok, image = self.capture.read()
                if not ok:
                    if not received and time.perf_counter() < deadline:
                        self._stop.wait(.05)
                        continue
                    raise CameraUnavailable('Camera read failed')
                received = True
                with self._condition:
                    self._latest = captured, image
                    self._condition.notify_all()
        except Exception as exc:
            with self._condition:
                self._error = CameraUnavailable(str(exc))
                self._condition.notify_all()
        finally:
            self.capture.release()

    def read_latest(self, timeout=None):
        with self._condition:
            if timeout is None:
                timeout = CAMERA_FRAME_TIMEOUT_S if self._has_frame else CAMERA_STARTUP_TIMEOUT_S
            ready = self._condition.wait_for(
                lambda: self._latest is not None or self._error is not None or self._stop.is_set(), timeout)
            if self._error is not None:
                raise self._error
            if not ready or self._stop.is_set():
                raise CameraUnavailable('Camera capture timed out or stopped')
            result, self._latest = self._latest, None
            self._has_frame = True
            return result

    def cancel(self):
        self._stop.set()
        with self._condition:
            self._condition.notify_all()

    def release(self):
        self.cancel()
        self._thread.join(timeout=CAMERA_STARTUP_TIMEOUT_S)
        if self._thread.is_alive():
            raise RuntimeError('Camera capture has not stopped')


class LatestResultWorker:
    """Overlap landmark inference with IK; discard superseded results."""
    def __init__(self, produce):
        self._produce = produce
        self._results = queue.Queue(maxsize=1)
        self._stop = threading.Event()
        self._error = None
        self._thread = threading.Thread(target=self._run, daemon=True, name='latest-landmarks')
        self._thread.start()

    def _run(self):
        try:
            while not self._stop.is_set():
                try:
                    result = self._produce()
                except queue.Empty:
                    continue
                if self._stop.is_set():
                    break
                try:
                    self._results.get_nowait()
                except queue.Empty:
                    pass
                self._results.put_nowait(result)
        except Exception as exc:
            self._error = exc

    def get(self, timeout=1):
        if self._error is not None:
            raise self._error
        try:
            result = self._results.get(timeout=timeout)
        except queue.Empty:
            if self._error is not None:
                raise self._error
            raise
        if self._error is not None:
            raise self._error
        return result

    def close(self):
        self._stop.set()
        self._thread.join(timeout=CAMERA_STARTUP_TIMEOUT_S + 1)
        if self._thread.is_alive():
            raise RuntimeError('Landmark inference has not stopped')


def select_result(result, side, confidence, single_hand=False):
    if single_hand and len(result.handedness) != 1:
        return None
    candidates = [i for i, categories in enumerate(result.handedness)
                  if categories and (single_hand or categories[0].category_name.lower() == side.lower())
                  and categories[0].score >= confidence]
    if len(candidates) != 1:
        return None
    index = candidates[0]
    return SimpleNamespace(handedness=[result.handedness[index]],
                           gestures=[result.gestures[index]] if getattr(result, 'gestures', None) else [],
                           hand_landmarks=[result.hand_landmarks[index]],
                           hand_world_landmarks=[result.hand_world_landmarks[index]])


def gesture_landmarks(result):
    """Copy the selected raw hand and mirror only its preview coordinates."""
    return ([[float(p.x), float(p.y), float(p.z)] for p in result.hand_world_landmarks[0]],
            [[1.0 - float(p.x), float(p.y)] for p in result.hand_landmarks[0]])


def run(args, emit):
    # Library diagnostics must not mix with the bridge protocol on stdout.
    import cv2
    import mediapipe as mp
    import numpy as np
    import torch
    import orca_core
    from orca_teleop.ingress.mediapipe.publisher import MediaPipePublisher, _draw_hand_landmarks
    from orca_teleop.retargeting.retargeter import Retargeter, TargetPose

    config_path = Path(args.settings).resolve()
    config = json.loads(config_path.read_text(encoding='utf-8'))
    for package, expected in config['versions'].items():
        actual = importlib.metadata.version(package)
        if actual != expected:
            raise RuntimeError(f'{package}: expected {expected}, found {actual}')
    torch.set_num_threads(2)
    model = config['models'][args.side]
    paths = {'config': str(Path(orca_core.__file__).resolve().parent / model['config']),
             'urdf': str((config_path.parent / model['urdf']).resolve())}
    emit(kind='status', message='Loading the official URDF retargeter...')
    retargeter = Retargeter.from_paths(paths['config'], paths['urdf'], backend=config['backend'])
    joints = set(retargeter.config.finger_joint_ids)
    if len(joints) != 16 or 'wrist' in joints:
        raise ValueError('Invalid upstream URDF finger joint set')

    class PipePublisher(MediaPipePublisher):
        def __init__(self):
            self.results = queue.Queue(maxsize=1)
            self.submission = None
            super().__init__(handedness=args.side.lower(), confidence=args.confidence, show_video=False,
                             camera_index=args.camera, camera_size=(640, 480))
            # Detect both hands so a second hand cannot hide the selected side.
            # The official publisher still extracts the selected hand's points.
            self._landmarker.close()
            self.gesture_enabled = bool(config.get('gesture_model_path'))
            model_path = ((config_path.parent / config['gesture_model_path']).resolve()
                          if self.gesture_enabled else
                          Path(sys.modules[MediaPipePublisher.__module__].__file__).with_name('hand_landmarker.task'))
            if not model_path.is_file():
                raise FileNotFoundError(f'Missing gesture model: {model_path}; run scripts/setup_gesture_model.py')
            options_type = mp.tasks.vision.GestureRecognizerOptions if self.gesture_enabled else mp.tasks.vision.HandLandmarkerOptions
            task_type = mp.tasks.vision.GestureRecognizer if self.gesture_enabled else mp.tasks.vision.HandLandmarker
            options = options_type(
                base_options=mp.tasks.BaseOptions(str(model_path)),
                running_mode=mp.tasks.vision.RunningMode.LIVE_STREAM, num_hands=2,
                min_hand_detection_confidence=0.5, min_hand_presence_confidence=0.5,
                min_tracking_confidence=0.5, result_callback=self._on_result)
            self._landmarker = task_type.create_from_options(options)

        def _on_result(self, result, output_image, timestamp_ms):
            submission = self.submission
            if submission is None or submission[0] != timestamp_ms:
                return
            points, score, landmarks = None, 0.0, None
            world_landmarks, image_landmarks = None, None
            gesture, gesture_score = None, 0.0
            detected = ', '.join(f'{c[0].category_name} {c[0].score:.0%}'
                                 for c in result.handedness if c) or 'No hand skeleton'
            result = select_result(result, self._handedness, self._confidence, single_hand=True)
            if result is not None:
                category = result.handedness[0][0]
                if category.score >= self._confidence:
                    # Same world-point extraction as the official publisher.
                    # In single-hand mode anatomical label changes must not
                    # discard a valid back-of-hand skeleton. Never select among
                    # two hands or replay the previous hand's points.
                    points = np.array([[p.x, p.y, p.z] for p in result.hand_world_landmarks[0]], dtype=np.float32)
                    score, landmarks = float(category.score), result.hand_landmarks[0]
                    world_landmarks, image_landmarks = gesture_landmarks(result)
                    if result.gestures and result.gestures[0]:
                        top = max(result.gestures[0], key=lambda item: item.score)
                        gesture, gesture_score = top.category_name, float(top.score)
            if self.results.full():
                try:
                    self.results.get_nowait()
                except queue.Empty:
                    pass
            self.results.put_nowait((submission[1], submission[2], points, score, landmarks, submission[3],
                                    world_landmarks, image_landmarks, gesture, gesture_score, detected))

    publisher = PipePublisher()
    cap = None
    inference = None
    stop = threading.Event()
    try:
        emit(kind='status', message='Warming up the gesture model; initial loading may take several seconds...')
        warm_started = time.perf_counter()
        warm_ms = int(warm_started * 1000)
        warm_image = np.zeros((480, 640, 3), dtype=np.uint8)
        publisher.submission = (warm_ms, warm_started, warm_image, 'model-warmup')
        warm_submit = publisher._landmarker.recognize_async if publisher.gesture_enabled else publisher._landmarker.detect_async
        warm_submit(mp.Image(image_format=mp.ImageFormat.SRGB, data=warm_image), warm_ms)
        try:
            publisher.results.get(timeout=CAMERA_STARTUP_TIMEOUT_S)
        except queue.Empty:
            # Warmup is opportunistic: a slow first inference must not turn a
            # usable camera into a permanent startup failure.
            pass
        publisher.submission = None
        emit(kind='status', message='orca_teleop ready / 16-joint URDF / ' + config['backend'],
             versions=config['versions'], joints=sorted(joints), prefix=sys.prefix,
             gesture_model='MediaPipe Gesture Recognizer' if publisher.gesture_enabled else None)
        if args.check:
            return

        camera_commands = queue.Queue()
        if not args.defer_camera:
            camera_commands.put((args.camera, 'diagnostic'))
        def read_control():
            # Private stdin EOF also stops the worker if the owner disappears.
            for line in sys.stdin:
                if line.strip() == 'stop':
                    break
                if line.strip() == 'pause':
                    camera_commands.put(None)
                elif line.startswith('camera '):
                    fields = line.split()
                    if len(fields) != 3 or not fields[1].isdigit():
                        break
                    value = int(fields[1])
                    if not 0 <= value <= 20:
                        break
                    camera_commands.put((value, fields[2]))
            stop.set()
            camera_commands.put(None)
        threading.Thread(target=read_control, daemon=True, name='upstream-control').start()
        if args.defer_camera:
            emit(kind='status', message='Models ready / Camera closed until Hand tracking opens')
        fixed_image = cv2.imread(args.image) if args.image else None
        if args.image and fixed_image is None:
            raise ValueError('Cannot read diagnostic image')
        camera_session = None
        sequence, last_ms = 0, warm_ms
        camera_has_frame = False

        def detect_frame():
            nonlocal last_ms
            captured = time.perf_counter()
            if fixed_image is not None:
                bgr = fixed_image.copy()
            else:
                captured, bgr = cap.read_latest()
            started = time.perf_counter()
            scale = min(640 / bgr.shape[1], 480 / bgr.shape[0], 1)
            if scale != 1:
                bgr = cv2.resize(bgr, (round(bgr.shape[1] * scale), round(bgr.shape[0] * scale)))
            stamp_ms = max(last_ms + 1, int(captured * 1000))
            last_ms = stamp_ms
            publisher.submission = (stamp_ms, captured, bgr, camera_session)
            submit = publisher._landmarker.recognize_async if publisher.gesture_enabled else publisher._landmarker.detect_async
            submit(mp.Image(image_format=mp.ImageFormat.SRGB,
                            data=cv2.cvtColor(bgr, cv2.COLOR_BGR2RGB)), stamp_ms)
            result = publisher.results.get(timeout=1)
            return result, (time.perf_counter() - started) * 1000, time.perf_counter()

        while not stop.is_set():
            try:
                request = camera_commands.get(timeout=0.1) if camera_session is None else camera_commands.get_nowait()
            except queue.Empty:
                if camera_session is None:
                    continue
            else:
                # Process the latest request, but always release the old capture.
                while not camera_commands.empty():
                    request = camera_commands.get_nowait()
                if isinstance(cap, LatestCapture):
                    cap.cancel()
                if inference is not None:
                    inference.close()
                    inference = None
                if cap is not None:
                    cap.release()
                    cap = None
                publisher.submission = None
                while not publisher.results.empty():
                    publisher.results.get_nowait()
                camera_session = None
                if stop.is_set():
                    break
                if request is None:
                    emit(kind='status', message='Camera stopped / Models retained')
                    continue
                camera_index, camera_session = request
                camera_has_frame = False
                emit(kind='status', camera_session=camera_session,
                     message='Opening camera; allowing up to 5 seconds for the first frame...')
                if fixed_image is None:
                    cap = open_camera(cv2, camera_index, stop, lambda: not camera_commands.empty())
                    if cap is None:
                        emit(kind='status', camera_session=camera_session, camera_closed=True,
                             message=f'Cannot open camera {camera_index}; select another index and retry')
                        camera_session = None
                        continue
                    cap.set(cv2.CAP_PROP_FRAME_WIDTH, 640)
                    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 480)
                    cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)
                    cap = LatestCapture(cap)
                    inference = LatestResultWorker(detect_frame)
            try:
                result, inference_ms, detected_at = inference.get() if inference is not None else detect_frame()
                (captured, bgr, points, confidence, landmarks, result_session,
                 world_landmarks, image_landmarks, gesture, gesture_score, detected) = result
            except queue.Empty:
                emit(kind='status', camera_session=camera_session,
                     message=('Camera is preparing its first frame. Please wait...' if not camera_has_frame else
                              'Upstream tracking timeout; target output paused'))
                continue
            except CameraUnavailable as exc:
                # Retain MediaPipe and IK state; retry only the camera session.
                if isinstance(cap, LatestCapture):
                    cap.cancel()
                if inference is not None:
                    inference.close()
                    inference = None
                if cap is not None:
                    cap.release()
                    cap = None
                publisher.submission = None
                emit(kind='status', camera_session=camera_session, camera_closed=True,
                     message=f'Camera temporarily unavailable; model retained. Retry the camera: {exc}')
                camera_session = None
                continue
            if result_session != camera_session:
                continue
            camera_has_frame = True
            targets = None
            message = 'Waiting for a single-hand skeleton (show only one hand): ' + detected
            retarget_started = time.perf_counter()
            if points is not None:
                result = retargeter.retarget(TargetPose(points, source='mediapipe'))
                if result is None:
                    message = 'Calibrating hand scale over 30 frames; keep your hand visible'
                else:
                    values = result.as_dict()
                    targets = {joint: float(values[joint]) for joint in joints}
                    if not all(np.isfinite(value) for value in targets.values()):
                        raise ValueError('Upstream retargeter produced non-finite angles')
                    message = 'Live single-hand following / 16 joints / Detected: ' + detected
            retarget_ms = (time.perf_counter() - retarget_started) * 1000
            preview_started = time.perf_counter()
            if points is not None:
                _draw_hand_landmarks(bgr, landmarks)
            ok, jpeg = cv2.imencode('.jpg', cv2.flip(bgr, 1), [cv2.IMWRITE_JPEG_QUALITY, 65])
            if not ok:
                raise RuntimeError('Camera image encoding failed')
            latency_ms = (time.perf_counter() - captured) * 1000
            message += f' / Processing time {latency_ms:.0f} ms'
            emit(kind='frame', sequence=sequence, captured_s=captured, camera_session=camera_session, side=args.side, unit='deg',
                 confidence=confidence, targets=targets, jpeg=base64.b64encode(jpeg).decode('ascii'), message=message,
                 processing_ms=latency_ms,
                 timings_ms=dict(inference=inference_ms, retarget=retarget_ms,
                                 result_wait=(retarget_started - detected_at) * 1000,
                                 preview=(time.perf_counter() - preview_started) * 1000),
                 world_landmarks=world_landmarks, image_landmarks=image_landmarks,
                 gesture=gesture, gesture_score=gesture_score)
            sequence += 1
            if args.image and sequence >= args.frames:
                return
            if fixed_image is not None:
                stop.wait(max(0, 1 / 30 - (time.perf_counter() - captured)))
    finally:
        try:
            if isinstance(cap, LatestCapture):
                cap.cancel()
            if inference is not None:
                inference.close()
        finally:
            try:
                if cap is not None:
                    cap.release()
            finally:
                publisher._landmarker.close()


def main():
    sys.stdout.reconfigure(encoding='utf-8')
    sys.stderr.reconfigure(encoding='utf-8')
    parser = argparse.ArgumentParser()
    parser.add_argument('--settings', required=True)
    parser.add_argument('--session', default='diagnostic')
    parser.add_argument('--side', choices=('Right',), default='Right')
    parser.add_argument('--camera', type=int, default=0)
    parser.add_argument('--confidence', type=float, default=0.7)
    parser.add_argument('--check', action='store_true')
    parser.add_argument('--defer-camera', action='store_true', help='Load models, then wait for a camera command on stdin')
    parser.add_argument('--image', help='Offline integration test image; never drives hardware')
    parser.add_argument('--frames', type=int, default=40)
    args = parser.parse_args()
    if not 0 <= args.camera <= 20 or not 0.5 <= args.confidence <= 1:
        parser.error('Invalid camera/confidence')
    output = sys.stdout

    def emit(**packet):
        packet.update(protocol=1, session=args.session)
        output.write(json.dumps(packet, ensure_ascii=False, allow_nan=False) + '\n')
        output.flush()
    try:
        with contextlib.redirect_stdout(sys.stderr):
            run(args, emit)
    except Exception as exc:
        emit(kind='status', message=f'Upstream startup/runtime failed: {exc}')
        raise


if __name__ == '__main__':
    main()
