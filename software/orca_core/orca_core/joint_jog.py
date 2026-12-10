"""Joint-space jogging with the same calibrated limits as visual following."""
import copy
import math
import threading

from .utils.timing import monotonic
from .vision.follow import FollowBridge, read_fresh_joint_positions
from .vision.tracking import Frame


# UI names describe joints; motor IDs and signs come from the connected config.
JOINT_GROUPS = (
    ('Little', (('pinky_pip', 'Tip flexion'), ('pinky_mcp', 'Base flexion'), ('pinky_abd', 'Side spread'))),
    ('Ring', (('ring_pip', 'Tip flexion'), ('ring_mcp', 'Base flexion'), ('ring_abd', 'Side spread'))),
    ('Middle', (('middle_pip', 'Tip flexion'), ('middle_mcp', 'Base flexion'), ('middle_abd', 'Side spread'))),
    ('Index', (('index_pip', 'Tip flexion'), ('index_mcp', 'Base flexion'), ('index_abd', 'Side spread'))),
    ('Thumb', (('thumb_dip', 'Tip flexion'), ('thumb_mcp', 'Mid flexion'),
                ('thumb_abd', 'Root spread'), ('thumb_cmc', 'Root flexion'))),
    ('Wrist', (('wrist', 'Wrist rotation'),)),
)
JOINT_LABELS = {joint: f'{finger} · {name}' for finger, joints in JOINT_GROUPS for joint, name in joints}


def wrist_bounds(settings, motor_map):
    if motor_map.get('wrist') != 1:
        raise ValueError('The wrist must map to motor 1 in the hand configuration')
    wrist = settings.get('manual_wrist', {})
    if not isinstance(wrist, dict):
        raise ValueError('Invalid wrist calibration configuration')
    if wrist.get('confirmed') is not True:
        raise ValueError('Wrist endpoints are unmeasured. Motor 1 is locked; select fingers separately.')
    bounds = wrist.get('joint_limits_deg')
    if not isinstance(bounds, (list, tuple)) or len(bounds) != 2:
        raise ValueError('Enter the measured wrist range in joint_limits_deg')
    low, high = bounds
    if any(isinstance(v, bool) or not isinstance(v, (int, float)) or not math.isfinite(v) for v in bounds):
        raise ValueError('Wrist bounds must be finite numbers')
    if not 0 < high - low <= 180:
        raise ValueError('Wrist travel must be greater than 0 and at most 180 degrees')
    return low, high


class JogBridge(FollowBridge):
    def validate_frame(self, frame, now):
        # Manual startup has no camera frame; this timestamp bounds the period
        # between the operator's arm request and enabling torque.
        if not 0 <= now - frame.timestamp <= self.settings['frame_timeout_s']:
            raise ValueError('Manual control startup timeout; enable was cancelled. Try again.')

    def arm_joints(self, hand, joints, cancelled=lambda: False):
        if not joints or len(set(joints)) != len(joints) or not set(joints) <= set(JOINT_LABELS):
            raise ValueError('Select valid finger or wrist joints')
        # Reuse the hardware checks, torque preloading and fault latches. Manual
        # targets use the hand ROM rather than camera geometry or preview limits.
        settings = copy.deepcopy(self.settings)
        settings['joint_mapping'] = {joint: dict(min_deg=-360, max_deg=360) for joint in joints}
        if 'wrist' in joints:
            low, high = wrist_bounds(settings, hand.config.joint_to_motor_map)
            settings['joint_mapping']['wrist'] = dict(min_deg=low, max_deg=high)
        self.settings = settings
        frame = Frame(0, monotonic(), None, dict.fromkeys(joints, 0.0), 'Right', 1.0, '')
        super().arm(hand, frame, cancelled)

    def move(self, delta):
        if not math.isfinite(delta) or abs(delta) > 1:
            raise ValueError('Each joint step must be within +/-1 degree')
        if not self.active or not self.hand.is_connected() or self.hand.motor_client.load_faults:
            raise ValueError('Control is inactive, disconnected, or protection is locked')
        targets = {joint: min(self.bounds[joint][1], max(self.bounds[joint][0], value + delta))
                   for joint, value in self.targets.items()}
        self.hand.set_joint_positions(targets)
        self.targets = targets

    def hold(self):
        if not self.active:
            return
        if not self.hand.is_connected() or self.hand.motor_client.load_faults:
            raise ValueError('Disconnected or protection is locked')
        positions = read_fresh_joint_positions(self.hand)
        targets = {}
        for joint in self.targets:
            value = positions[joint]
            low, high = self.bounds[joint]
            if not math.isfinite(value) or not low <= value <= high:
                raise ValueError('Current position is outside the calibrated joint range')
            targets[joint] = value
        self.hand.set_joint_positions(targets)
        self.targets = targets


class JogWorker:
    """Serial work stays off Tk; a missing UI heartbeat revokes torque."""
    def __init__(self, hand, settings, joints):
        self.bridge = JogBridge(settings)
        self._hand, self._joints = hand, tuple(joints)
        self._lock = threading.Lock()
        self._stop = threading.Event()
        self._heartbeat = monotonic()
        self._direction, self._speed, self._press_id = 0, 5.0, 0
        self._pressed_at = 0.0
        self._pending_step = None
        self._status = 'Checking calibration and protection...'
        self._targets = {}
        self._active = False
        self._thread = threading.Thread(target=self._run, daemon=True, name='orca-joint-jog')
        self._thread.start()

    @property
    def engaged(self):
        return self._thread.is_alive() or self.bridge.hand is not None

    def snapshot(self):
        with self._lock:
            return self._status, self._active, dict(self._targets)

    def heartbeat(self):
        with self._lock:
            self._heartbeat = monotonic()

    def press(self, direction, speed):
        if direction not in (-1, 1) or not math.isfinite(speed) or not 1 <= speed <= 15:
            raise ValueError('Choose a jog speed between 1 and 15 degrees/s')
        with self._lock:
            if self._active and not self._stop.is_set() and self._direction == 0:
                self._direction, self._speed = direction, speed
                self._press_id += 1
                self._pressed_at = monotonic()
                # One replaceable step, never a queue of clicks to replay later.
                self._pending_step = (direction, self._press_id)

    def release(self):
        with self._lock:
            self._direction = 0

    def stop(self):
        self._stop.set()
        self._clear_intent()

    def _clear_intent(self):
        with self._lock:
            self._direction = 0
            self._pending_step = None

    def close(self):
        self.stop()
        self._thread.join(timeout=5)
        if self.engaged:
            raise RuntimeError('Manual stop is not confirmed; check the device')

    def _publish(self, message):
        with self._lock:
            self._status, self._active = message, self.bridge.active
            self._targets = dict(self.bridge.targets)

    def _run(self):
        message = 'Manual control stopped / Torque released'
        try:
            self.bridge.arm_joints(self._hand, self._joints, self._stop.is_set)
            self._publish('Ready: tap to adjust by 1 degree; hold to rotate continuously; release to stop.')
            continuous_press = None
            while not self._stop.wait(0.05):
                now = monotonic()
                with self._lock:
                    stamp, direction, speed, press = self._heartbeat, self._direction, self._speed, self._press_id
                    pressed_at, pending = self._pressed_at, self._pending_step
                    self._pending_step = None
                if now - stamp > 0.35:
                    raise ValueError('UI heartbeat timeout; control stopped')
                if not self._hand.is_connected() or self._hand.motor_client.load_faults:
                    raise ValueError('Disconnected or protection is locked; inspect the device and reconnect')
                if self._stop.is_set():
                    break
                if continuous_press is not None and (not direction or press != continuous_press):
                    self.bridge.hold()
                    continuous_press = None
                if self._stop.is_set():
                    break
                if pending is not None:
                    self.bridge.move(float(pending[0]))
                elif direction and now - pressed_at >= 0.35:
                    self.bridge.move(direction * speed * 0.05)
                    continuous_press = press
                self._publish('Armed / Tap to step; release to stop jogging; Esc releases torque')
        except Exception as exc:
            message = str(exc)
        finally:
            self._clear_intent()
            try:
                self.bridge.stop()
            except Exception as exc:
                message += f'; {exc}'
                # Keep retrying while the connection exists; the launcher also
                # makes a final disconnect attempt during application shutdown.
                while self._hand.is_connected():
                    self._publish(message)
                    threading.Event().wait(0.1)
                    try:
                        self.bridge.stop()
                        break
                    except Exception:
                        pass
            self._publish(message)
