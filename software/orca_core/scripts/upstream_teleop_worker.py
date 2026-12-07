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


def select_result(result, side, confidence):
    candidates = [i for i, categories in enumerate(result.handedness)
                  if categories and categories[0].category_name.lower() == side.lower()
                  and categories[0].score >= confidence]
    if len(candidates) != 1:
        return None
    index = candidates[0]
    return SimpleNamespace(handedness=[result.handedness[index]],
                           hand_landmarks=[result.hand_landmarks[index]],
                           hand_world_landmarks=[result.hand_world_landmarks[index]])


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
            model_path = Path(sys.modules[MediaPipePublisher.__module__].__file__).with_name('hand_landmarker.task')
            options = mp.tasks.vision.HandLandmarkerOptions(
                base_options=mp.tasks.BaseOptions(str(model_path)),
                running_mode=mp.tasks.vision.RunningMode.LIVE_STREAM, num_hands=2,
                min_hand_detection_confidence=args.confidence, min_hand_presence_confidence=args.confidence,
                min_tracking_confidence=args.confidence, result_callback=self._on_result)
            self._landmarker = mp.tasks.vision.HandLandmarker.create_from_options(options)

        def _on_result(self, result, output_image, timestamp_ms):
            submission = self.submission
            if submission is None or submission[0] != timestamp_ms:
                return
            points, score, landmarks = None, 0.0, None
            result = select_result(result, self._handedness, self._confidence)
            if result is not None:
                category = result.handedness[0][0]
                if category.category_name.lower() == self._handedness and category.score >= self._confidence:
                    # Use the official publisher's hand selection / world-point
                    # extraction; replace only its outgoing transport.
                    super()._on_result(result, output_image, timestamp_ms)
                    with self._lock:
                        points = self._latest_keypoints.copy()
                    score, landmarks = float(category.score), result.hand_landmarks[0]
            if self.results.full():
                try:
                    self.results.get_nowait()
                except queue.Empty:
                    pass
            self.results.put_nowait((submission[1], submission[2], points, score, landmarks, submission[3]))

    publisher = PipePublisher()
    cap = None
    stop = threading.Event()
    try:
        emit(kind='status', message='orca_teleop ready / 16-joint URDF / ' + config['backend'],
             versions=config['versions'], joints=sorted(joints), prefix=sys.prefix)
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
        sequence, last_ms = 0, -1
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
                if fixed_image is None:
                    cap = cv2.VideoCapture(camera_index)
                    if not cap.isOpened():
                        cap.release()
                        cap = None
                        emit(kind='status', camera_session=camera_session, camera_closed=True,
                             message=f'Cannot open camera {camera_index}; select another index and retry')
                        camera_session = None
                        continue
                    cap.set(cv2.CAP_PROP_FRAME_WIDTH, 640)
                    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 480)
                    cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)
            captured = time.perf_counter()
            ok, bgr = (True, fixed_image.copy()) if fixed_image is not None else cap.read()
            if not ok:
                raise RuntimeError('Camera read failed')
            scale = min(640 / bgr.shape[1], 480 / bgr.shape[0], 1)
            bgr = cv2.resize(bgr, (round(bgr.shape[1] * scale), round(bgr.shape[0] * scale)))
            stamp_ms = max(last_ms + 1, int(captured * 1000))
            last_ms = stamp_ms
            publisher.submission = (stamp_ms, captured, bgr, camera_session)
            publisher._landmarker.detect_async(mp.Image(image_format=mp.ImageFormat.SRGB,
                                                        data=cv2.cvtColor(bgr, cv2.COLOR_BGR2RGB)), stamp_ms)
            try:
                captured, bgr, points, confidence, landmarks, result_session = publisher.results.get(timeout=1)
            except queue.Empty:
                emit(kind='status', message='Upstream tracking timeout; target output paused')
                continue
            if result_session != camera_session:
                continue
            targets = None
            message = 'Requested hand not detected; following paused'
            if points is not None:
                result = retargeter.retarget(TargetPose(points, source='mediapipe'))
                if result is None:
                    message = 'Calibrating hand scale over 30 frames; keep your hand visible'
                else:
                    values = result.as_dict()
                    targets = {joint: float(values[joint]) for joint in joints}
                    if not all(np.isfinite(value) for value in targets.values()):
                        raise ValueError('Upstream retargeter produced non-finite angles')
                    message = 'Full URDF retargeting / 16 joints'
                _draw_hand_landmarks(bgr, landmarks)
            ok, jpeg = cv2.imencode('.jpg', cv2.flip(bgr, 1), [cv2.IMWRITE_JPEG_QUALITY, 65])
            if not ok:
                raise RuntimeError('Camera image encoding failed')
            emit(kind='frame', sequence=sequence, captured_s=captured, camera_session=camera_session, side=args.side, unit='deg',
                 confidence=confidence, targets=targets, jpeg=base64.b64encode(jpeg).decode('ascii'), message=message)
            sequence += 1
            if args.image and sequence >= args.frames:
                return
            stop.wait(max(0, 0.05 - (time.perf_counter() - captured)))
    finally:
        if cap is not None:
            cap.release()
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
