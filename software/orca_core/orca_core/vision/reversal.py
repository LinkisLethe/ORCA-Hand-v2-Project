"""Nonblocking encoder settling before a previously driven joint reverses."""
from dataclasses import dataclass
import math


@dataclass
class _Window:
    sign: int
    previous_sign: int
    since: float
    low: float
    high: float


class ReversalGate:
    """Require a stationary feedback window only for direction changes.

    Call after commanding zero speed and before starting a reverse command.
    ``offset`` must be a fresh, unwrapped encoder coordinate on the joint's
    confirmed travel arc. This helper neither writes motor commands nor changes
    the controller's existing unexpected-direction protection.
    """

    settle_s = 0.1
    tolerance_counts = 3

    def __init__(self):
        self._windows = {}

    def reset(self, joint):
        """Discard a pending window when its motion request is cancelled."""
        self._windows.pop(joint, None)

    def ready(self, joint, sign, previous_sign, has_started, offset, now):
        """Return whether a command may start, without waiting or doing I/O.

        ``has_started`` records any prior nonzero command, even if the motor is
        currently inactive after reaching the target's deadband. A request to
        resume the old direction cancels a pending reversal immediately.
        """
        if sign not in (-1, 1) or previous_sign not in (-1, 1):
            raise ValueError('Motor directions must be -1 or +1')
        if not math.isfinite(offset) or not math.isfinite(now):
            raise ValueError('Reversal settling requires finite feedback and time')
        if not has_started or sign == previous_sign:
            self.reset(joint)
            return True

        window = self._windows.get(joint)
        if (window is None or window.sign != sign or
                window.previous_sign != previous_sign or now < window.since):
            self._windows[joint] = _Window(sign, previous_sign, now, offset, offset)
            return False

        low, high = min(window.low, offset), max(window.high, offset)
        if high - low > self.tolerance_counts:
            # Checking the whole window, rather than each individual delta,
            # prevents a sequence of small coast movements from looking still.
            self._windows[joint] = _Window(sign, previous_sign, now, offset, offset)
            return False
        window.low, window.high = low, high
        return now - window.since >= self.settle_s
