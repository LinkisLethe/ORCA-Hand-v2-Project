"""Capture a stable human-hand example without reading or moving motors."""
import math

import numpy as np

from .gestures import canonical_name, extract_features


class GestureSampler:
    """Three seconds of fresh, distinct camera observations of one hand shape."""
    duration = 3.0
    min_frames = 15
    min_coverage = 2.0
    # Features share the classifier's dimensionless scale. Keep training noise
    # below its 0.10 RMS match radius, so mixed poses cannot become a template.
    max_rms_deviation = 0.06
    max_feature_spread = 0.20

    def __init__(self, settings, started, name, side='Right'):
        self.name = canonical_name(name)
        if side not in ('Right', 'Left'):
            raise ValueError('Select Left or Right hand')
        if not math.isfinite(started):
            raise ValueError('Invalid capture start time')
        self.side, self.started = side, started
        self.timeout = settings['frame_timeout_s']
        self.min_confidence = settings['min_confidence']
        self.frames, self.sequences = [], set()
        self._last_timestamp = None

    def add(self, frame, now):
        """Return a median template when ready; invalid captures raise ValueError.

        A repeated UI poll never contributes a frame or completes the capture.
        Robot targets and RGB data are deliberately not used or saved.
        """
        if (not math.isfinite(now) or now < self.started or frame is None
                or frame.side != self.side
                or not math.isfinite(frame.timestamp)
                or not 0 <= now - frame.timestamp <= self.timeout
                or not math.isfinite(frame.confidence)
                or frame.confidence < self.min_confidence
                or frame.world_landmarks is None):
            raise ValueError('Capture cancelled: hand lost, low confidence, or stale frame. Capture again')
        if type(frame.sequence) is not int:
            raise ValueError('Capture cancelled: invalid frame sequence')
        if (frame.timestamp < self.started or frame.sequence in self.sequences
                or (self._last_timestamp is not None and frame.timestamp <= self._last_timestamp)):
            return None
        if self._last_timestamp is not None and frame.timestamp - self._last_timestamp > self.timeout:
            raise ValueError('Capture cancelled: frame stream interrupted. Keep your hand visible and capture again')
        features = extract_features(frame.world_landmarks)
        self.frames.append((frame.timestamp, features))
        self.sequences.add(frame.sequence)
        self._last_timestamp = frame.timestamp
        if now - self.started < self.duration:
            return None
        if len(self.frames) < self.min_frames or self.frames[-1][0] - self.frames[0][0] < self.min_coverage:
            raise ValueError('Not enough valid frames. Capture again with at least 15 frames spanning 2 seconds.')

        values = np.asarray([row for _, row in self.frames])
        center = np.median(values, axis=0)
        deviations = np.sqrt(np.mean((values - center) ** 2, axis=1))
        spread = np.percentile(values, 95, axis=0) - np.percentile(values, 5, axis=0)
        if np.percentile(deviations, 95) > self.max_rms_deviation or np.max(spread) > self.max_feature_spread:
            raise ValueError('Gesture changed too much. Hold the same gesture steady for 3 seconds and capture again')
        return dict(name=self.name, side=self.side, features=center.tolist())
