"""Local MediaPipe inference. Camera frames are not recorded or uploaded."""
from dataclasses import dataclass
import json
import math
from pathlib import Path
import threading

import numpy as np

from ..utils.timing import monotonic


FINGER_BASES = {'index': 5, 'middle': 9, 'ring': 13, 'pinky': 17}
CONNECTIONS = [(0, 1), (1, 2), (2, 3), (3, 4), (0, 5), (5, 9),
               (9, 13), (13, 17), (0, 17)] + [
                   (base + i, base + i + 1) for base in FINGER_BASES.values() for i in range(3)]


def bend(a, b, c):
    first, second = b - a, c - b
    lengths = np.linalg.norm(first) * np.linalg.norm(second)
    if lengths < 1e-10:
        raise ValueError('Coincident hand landmarks; mapping paused')
    return math.degrees(math.acos(float(np.clip(np.dot(first, second) / lengths, -1, 1))))


def joint_angles(world):
    """Estimate ten flexion angles in degrees; no wrist or abduction commands."""
    p = np.asarray(world, dtype=float)
    if p.shape != (21, 3) or not np.isfinite(p).all():
        raise ValueError('Expected 21 valid 3D hand landmarks')
    result = {'thumb_mcp': bend(p[1], p[2], p[3]),
              'thumb_dip': bend(p[2], p[3], p[4])}
    for finger, base in FINGER_BASES.items():
        result[f'{finger}_mcp'] = bend(p[0], p[base], p[base + 1])
        result[f'{finger}_pip'] = bend(p[base], p[base + 1], p[base + 2])
    return result


def load_settings(path):
    path = Path(path).resolve()
    settings = json.loads(path.read_text(encoding='utf-8'))
    if type(settings.get('auto_follow', False)) is not bool:
        raise ValueError('auto_follow must be boolean')
    if type(settings.get('check_motion_direction', True)) is not bool:
        raise ValueError('check_motion_direction must be boolean')
    for key in ('frame_timeout_s', 'smoothing_s', 'max_joint_speed_deg_s', 'command_hz'):
        value = settings[key]
        if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value) or value <= 0:
            raise ValueError(f'{key} must be a finite positive number')
    if not 1 <= settings['command_hz'] <= 50:
        raise ValueError('command_hz must be between 1 and 50')
    speed = settings.get('motor_speed_counts_s')
    if speed is not None and (type(speed) is not int or not 30 <= speed <= 300):
        raise ValueError('motor_speed_counts_s must be an integer between 30 and 300')
    thumb_speed = settings.get('thumb_motor_speed_counts_s', speed)
    if thumb_speed is not None and (type(thumb_speed) is not int or not 30 <= thumb_speed <= 300):
        raise ValueError('thumb_motor_speed_counts_s must be an integer between 30 and 300')
    if isinstance(settings['min_confidence'], bool) or not 0.5 <= settings['min_confidence'] <= 1:
        raise ValueError('min_confidence must be between 0.5 and 1')
    supported = {'thumb_mcp', 'thumb_dip'} | {f'{finger}_{joint}' for finger in FINGER_BASES for joint in ('mcp', 'pip')}
    mappings = settings['joint_mapping']
    if not mappings or not set(mappings) <= supported:
        raise ValueError('joint_mapping must contain only supported finger flexion joints')
    for joint, entry in mappings.items():
        values = [entry[k] for k in ('gain', 'offset_deg', 'min_deg', 'max_deg')]
        if any(isinstance(v, bool) or not isinstance(v, (int, float)) or not math.isfinite(v) for v in values):
            raise ValueError(f'{joint} has invalid mapping values')
        if entry['min_deg'] >= entry['max_deg'] or entry['gain'] == 0:
            raise ValueError(f'{joint} has an invalid mapping range or direction')
    settings['model_path'] = str((path.parent / settings['model_path']).resolve())
    return settings


def map_angles(angles, settings):
    result = {}
    for joint, mapping in settings['joint_mapping'].items():
        value = float(angles[joint]) * mapping['gain'] + mapping['offset_deg']
        if not math.isfinite(value):
            raise ValueError('Joint mapping contains non-finite values')
        result[joint] = min(mapping['max_deg'], max(mapping['min_deg'], value))
    return result


@dataclass(frozen=True)
class Frame:
    sequence: int
    timestamp: float
    rgb: object
    targets: dict | None
    side: str
    confidence: float
    message: str
    # Raw MediaPipe world coordinates, independent of motor mapping. Image
    # coordinates match the mirrored preview, in normalized image units.
    world_landmarks: tuple | None = None
    image_landmarks: tuple | None = None
    gesture: str | None = None
    gesture_score: float = 0.0


def validated_landmarks(world, image):
    """Discard malformed optional recognition data without affecting tracking.

    A hand at the image edge may have slightly offscreen landmarks. Preserve
    those coordinates; the preview clamps its bounding box to the image.
    """
    try:
        world, image = np.asarray(world), np.asarray(image)
        if (world.shape != (21, 3) or image.shape != (21, 2)
                or world.dtype.kind not in 'iuf' or image.dtype.kind not in 'iuf'
                or not np.isfinite(world).all() or not np.isfinite(image).all()
                or np.max(np.abs(world)) > 10 or np.min(image) < -1 or np.max(image) > 2):
            return None, None
        return (tuple(tuple(float(v) for v in row) for row in world),
                tuple(tuple(float(v) for v in row) for row in image))
    except (TypeError, ValueError, OverflowError):
        return None, None


def select_hand(result, side, confidence):
    matches = []
    for index, categories in enumerate(result.handedness):
        if categories and categories[0].category_name == side and categories[0].score >= confidence:
            matches.append((index, categories[0].score))
    # Ambiguous identity must not silently switch which person's hand drives motors.
    return matches[0] if len(matches) == 1 else None


class CameraTracker:
    def __init__(self, settings):
        self.settings = settings
        self._lock = threading.Lock()
        self._stop = threading.Event()
        self._thread = None
        self._frame = None
        self._status = 'Camera offline'

    def snapshot(self):
        with self._lock:
            return self._frame, self._status

    @property
    def running(self):
        return self._thread is not None and self._thread.is_alive()

    def start(self, index=0, side='Right'):
        if self.running:
            raise ValueError('Camera is still running or shutting down')
        if type(index) is not int or not 0 <= index <= 20 or side not in ('Left', 'Right'):
            raise ValueError('Select a valid camera index and handedness')
        if not Path(self.settings['model_path']).is_file():
            raise FileNotFoundError('Hand model missing; run python scripts/setup_vision.py')
        self._stop.clear()
        with self._lock:
            self._frame, self._status = None, 'Loading model and opening camera...'
        self._thread = threading.Thread(target=self._run, args=(index, side), daemon=True, name='orca-camera')
        self._thread.start()

    def stop(self):
        self._stop.set()
        with self._lock:
            self._frame, self._status = None, 'Camera stopped'
        if self._thread:
            self._thread.join(timeout=2)
        if self.running:
            with self._lock:
                self._status = 'Closing camera...'

    def _run(self, index, side):
        capture = None
        try:
            import cv2
            import mediapipe as mp
            from mediapipe.tasks.python import BaseOptions
            from mediapipe.tasks.python.vision import HandLandmarker, HandLandmarkerOptions, RunningMode
            options = HandLandmarkerOptions(
                base_options=BaseOptions(model_asset_path=self.settings['model_path']),
                running_mode=RunningMode.VIDEO, num_hands=2,
                min_hand_detection_confidence=self.settings['min_confidence'],
                min_hand_presence_confidence=self.settings['min_confidence'],
                min_tracking_confidence=self.settings['min_confidence'])
            with HandLandmarker.create_from_options(options) as detector:
                capture = cv2.VideoCapture(index)
                if not capture.isOpened():
                    raise RuntimeError('Cannot open camera; check its index, availability and system permissions')
                capture.set(cv2.CAP_PROP_FRAME_WIDTH, 640)
                capture.set(cv2.CAP_PROP_FRAME_HEIGHT, 480)
                capture.set(cv2.CAP_PROP_BUFFERSIZE, 1)
                sequence, last_ms = 0, -1
                while not self._stop.is_set():
                    # Timestamp before read: a blocked acquisition cannot appear fresh.
                    stamp = monotonic()
                    ok, bgr = capture.read()
                    if not ok:
                        raise RuntimeError('Camera stream interrupted')
                    rgb = cv2.cvtColor(bgr, cv2.COLOR_BGR2RGB)
                    image = mp.Image(image_format=mp.ImageFormat.SRGB, data=rgb)
                    last_ms = max(last_ms + 1, int(stamp * 1000))
                    result = detector.detect_for_video(image, last_ms)
                    match = select_hand(result, side, self.settings['min_confidence'])
                    targets, score = None, 0.0
                    world_landmarks, image_landmarks = None, None
                    message = 'Waiting for one confidently identified hand'
                    if match is not None:
                        selected, score = match
                        world = [[p.x, p.y, p.z] for p in result.hand_world_landmarks[selected]]
                        world_landmarks, image_landmarks = validated_landmarks(
                            world, [[1.0 - p.x, p.y] for p in result.hand_landmarks[selected]])
                        try:
                            targets = map_angles(joint_angles(world), self.settings)
                            message = 'Tracking / Angles are geometric estimates'
                        except ValueError as exc:
                            message = str(exc)
                        points = [(round(p.x * rgb.shape[1]), round(p.y * rgb.shape[0]))
                                  for p in result.hand_landmarks[selected]]
                        for a, b in CONNECTIONS:
                            cv2.line(rgb, points[a], points[b], (30, 215, 160), 2, cv2.LINE_AA)
                        for point in points:
                            cv2.circle(rgb, point, 4, (255, 190, 60), -1, cv2.LINE_AA)
                    sequence += 1
                    frame = Frame(sequence, stamp, cv2.flip(rgb, 1), targets, side, score, message,
                                  world_landmarks, image_landmarks)
                    with self._lock:
                        if not self._stop.is_set():
                            self._frame, self._status = frame, message
                    self._stop.wait(0.005)
        except Exception as exc:
            with self._lock:
                self._frame, self._status = None, f'Tracking stopped: {exc}'
        finally:
            if capture is not None:
                capture.release()
            if self._stop.is_set():
                with self._lock:
                    self._frame, self._status = None, 'Camera stopped'
