"""Guarded STS joint-space bridge and an independent camera-loss watchdog."""
import math
from contextlib import nullcontext
import queue
import threading

from ..hardware.motor_load_protection import LoadProtectionConfig
from ..utils.timing import monotonic


def read_fresh_joint_positions(hand):
    """Keep feedback and its validity flag together, preserving hand/bus lock order."""
    with getattr(hand, '_motor_lock', nullcontext()):
        client = hand.motor_client
        with client._bus_lock:
            positions = hand.get_joint_position().as_dict()
            if not client.last_read_ok:
                raise ValueError('Invalid joint feedback; control blocked')
            return positions


class TrackingUnavailable(ValueError):
    """Fresh visual tracking may recover; hardware/control faults may not."""


class FollowCancelled(ValueError):
    """An explicit stop or page pause cancelled a pending control operation."""


class FollowBridge:
    """All methods run on one worker; UI never writes to the motor bus."""

    def __init__(self, settings):
        self.settings = settings
        self.hand = None
        self.motor_ids = []
        self.active = False
        self.targets = {}
        self.bounds = {}
        self.last_time = 0.0
        self.last_sequence = None
        self.side = None

    def validate_frame(self, frame, now):
        if frame is None or frame.targets is None or not 0 <= now - frame.timestamp <= self.settings['frame_timeout_s']:
            raise TrackingUnavailable('Hand lost or frame stale. Following paused; waiting for a new frame.')
        if not math.isfinite(frame.confidence) or frame.confidence < self.settings['min_confidence'] or frame.side not in ('Left', 'Right') or (self.side is not None and frame.side != self.side):
            raise TrackingUnavailable('Low hand confidence or hand identity changed. Stopped; waiting for a new frame')
        if set(frame.targets) != set(self.settings['joint_mapping']) or not all(math.isfinite(v) for v in frame.targets.values()):
            raise ValueError('Invalid visual target angles')

    def arm(self, hand, frame, cancelled=lambda: False):
        if self.hand is not None:
            raise ValueError('Stop following and confirm torque is released first')
        self.side = None
        self.validate_frame(frame, monotonic())
        hardware = self.settings['hardware']
        imported = hardware.get('legacy_limit_import')
        if imported is not None and (not isinstance(imported, dict) or
                                     imported.get('coordinates_confirmed') is not True):
            raise ValueError('Legacy limits loaded; verify travel direction, zero reference and clearance before motion')
        if hardware.get('confirmed') is not True:
            raise ValueError('Hardware setup incomplete; verify calibration and protection in vision_teleop.json')
        if not hand.is_connected() or not hand.is_calibrated():
            raise ValueError('A connected, manually calibrated hand is required')
        if self.settings.get('source') == 'upstream' and getattr(hand.config, 'type', '') != frame.side.lower():
            raise ValueError('Upstream handedness does not match the hardware configuration')
        client = hand.motor_client
        if client.motor_type != 'sts3215':
            raise ValueError('Joint control currently supports STS3215 only')
        profiles = {int(mid): LoadProtectionConfig(**values) for mid, values in hardware['load_protection'].items()}
        limits = {int(mid): tuple(pair) for mid, pair in hardware['position_limits_counts'].items()}
        if set(profiles) != set(client.motor_ids) or set(limits) != set(client.motor_ids):
            raise ValueError('Every motor needs calibrated current protection and soft limits with clearance')
        for low, high in limits.values():
            if type(low) is not int or type(high) is not int or not 0 <= low < high <= 4095:
                raise ValueError('Position soft limits must be an integer interval within 0..4095, without wrapping')
        torque, speed = hardware['torque_limit_raw'], hardware['position_speed_counts_s']
        if type(torque) is not int or not 1 <= torque <= 1000 or type(speed) is not int or not 1 <= speed <= 32766:
            raise ValueError('Specify a valid torque cap and a nonzero motor speed')
        current = read_fresh_joint_positions(hand)
        joints = self.settings['joint_mapping']
        if not set(joints) <= set(hand.config.joint_to_motor_map):
            raise ValueError('Selected joints do not match the hand configuration')
        bounds = {}
        for joint, mapping in joints.items():
            low, high = hand.effective_joint_roms_dict[joint]
            low, high = max(low, mapping['min_deg']), min(high, mapping['max_deg'])
            value = current.get(joint)
            if not all(math.isfinite(v) for v in (low, high)) or low >= high or value is None or not math.isfinite(value) or not low <= value <= high:
                raise ValueError(f'{joint} current angle is outside the confirmed control range')
            bounds[joint] = (low, high)
        motor_ids = [hand.config.joint_to_motor_map[joint] for joint in joints]
        with client._bus_lock:
            state = client.read_position_velocity_current()
            if not client.last_read_ok:
                raise ValueError('Invalid motor feedback; cannot arm joint control')
        positions = dict(zip(client.motor_ids, state.position))
        for mid, position in positions.items():
            counts = position * 4096 / (2 * math.pi)
            if not math.isfinite(counts) or not limits[mid][0] <= counts <= limits[mid][1]:
                raise ValueError(f'Motor {mid} is outside the soft limits with clearance')
        self.hand, self.motor_ids = hand, motor_ids
        try:
            if hand.disable_torque(motor_ids):
                raise RuntimeError('Torque release not acknowledged')
            hand.set_control_mode('position', motor_ids)
            client.set_position_limits_counts(limits)
            existing = client.load_protection_configs
            if existing and existing != profiles:
                raise ValueError('Existing load protection differs from settings; reconnect before arming')
            if not existing:
                client.enable_load_protection(profiles)
            if client.load_faults:
                raise ValueError('Motor protection is locked; joint control prohibited')
            client.write_torque_limit(motor_ids, [torque] * len(motor_ids))
            client.write_profile_velocity(motor_ids, [speed] * len(motor_ids))
            # Preload measured positions before torque-on; never reuse an old goal.
            client.write_desired_pos(motor_ids, [positions[mid] for mid in motor_ids])
            self.validate_frame(frame, monotonic())
            if cancelled():
                raise ValueError('Following startup cancelled')
            if hand.enable_torque(motor_ids):
                raise RuntimeError('Torque enable not acknowledged by every motor')
            self.bounds = bounds
            self.targets = {joint: current[joint] for joint in joints}
            self.last_time, self.last_sequence = monotonic(), None
            self.side, self.active = frame.side, True
        except Exception:
            self.stop()
            raise

    def step(self, frame, now=None):
        now = monotonic() if now is None else now
        if not self.active:
            return
        self.validate_frame(frame, now)
        if not self.hand.is_connected() or self.hand.motor_client.load_faults:
            raise ValueError('Disconnected or protection locked; following stopped')
        if frame.sequence == self.last_sequence:
            return
        dt = min(max(0, now - self.last_time), 1 / self.settings['command_hz'])
        alpha = -math.expm1(-dt / self.settings['smoothing_s'])
        max_step = dt * self.settings['max_joint_speed_deg_s']
        targets = {}
        for joint, previous in self.targets.items():
            low, high = self.bounds[joint]
            target = min(high, max(low, frame.targets[joint]))
            change = min(max_step, max(-max_step, (target - previous) * alpha))
            targets[joint] = previous + change
        self.hand.set_joint_positions(targets)
        self.targets = targets
        self.last_time, self.last_sequence = now, frame.sequence

    def stop(self):
        self.active = False
        if self.hand is not None:
            if self.hand.disable_torque(self.motor_ids):
                raise RuntimeError('Follower torque release not acknowledged; retrying')
            self.hand = None


class FollowWorker:
    """Independent motor loop with bounded dropout standby where supported."""

    def __init__(self, tracker, settings, *, ui_timeout_s=None, bridge=None):
        if ui_timeout_s is not None and (not math.isfinite(ui_timeout_s) or ui_timeout_s <= 0):
            raise ValueError('UI heartbeat timeout must be finite and positive')
        self.tracker = tracker
        self.bridge = bridge if bridge is not None else FollowBridge(settings)
        self.interval = min(1 / settings['command_hz'], getattr(self.bridge, 'poll_interval_s', 1.0))
        self._requests = queue.Queue(maxsize=1)
        self._stop = threading.Event()
        self._exit = threading.Event()
        self._lock = threading.Lock()
        self._ui_timeout_s = ui_timeout_s
        self._ui_heartbeat = monotonic()
        self._arming = False
        self._status = 'View only / No motor commands'
        self._feedback = {}
        self.loop_ms = 0.0
        self.start_count = 0
        self.last_tracking_pause = None
        self._tracking_paused = False
        self._tracking_valid_at = None
        self.resume_count = 0
        self.fault = None
        self._thread = threading.Thread(target=self._run, daemon=True, name='orca-vision-follow')
        self._thread.start()

    def snapshot(self):
        with self._lock:
            return self._status

    def control_snapshot(self):
        with self._lock:
            phase = ('stopping' if self._stop.is_set() else 'fault' if self.fault else
                     'starting' if self._arming else 'paused' if self._tracking_paused else
                     'running' if self.bridge.active else 'idle')
            return phase, ({j: dict(v) for j, v in self._feedback.items()}
                           if self.bridge.active and phase == 'running' else {})

    def arm(self, hand):
        with self._lock:
            if self._exit.is_set():
                raise ValueError('Vision control closed')
            if self._arming or self.bridge.active or self.bridge.hand is not None:
                raise ValueError('Following is active or starting')
            if self._stop.is_set():
                raise ValueError('Releasing torque; wait before arming again')
            self._arming = True
            self.fault = None
            try:
                self._requests.put_nowait(hand)
            except Exception:
                self._arming = False
                raise

    @property
    def engaged(self):
        with self._lock:
            return self._arming or self.bridge.active or self.bridge.hand is not None

    def heartbeat(self):
        with self._lock:
            self._ui_heartbeat = monotonic()

    def _check_ui_lease(self):
        with self._lock:
            expired = (self._ui_timeout_s is not None and
                       monotonic() - self._ui_heartbeat > self._ui_timeout_s)
        if expired:
            raise ValueError('UI heartbeat timeout; following stopped. Re-arm manually.')

    def _arm_cancelled(self):
        if self._stop.is_set() or self._exit.is_set():
            raise FollowCancelled('Following stopped by operator / Torque release requested')
        self._check_ui_lease()
        return False

    def stop(self):
        self._stop.set()

    def close(self):
        self._exit.set()
        self._thread.join(timeout=5)
        if self._thread.is_alive() or self.bridge.hand is not None:
            raise RuntimeError('Vision stop is not confirmed; check the device and retry')

    def _set_status(self, message):
        with self._lock:
            self._status = message
            self._feedback = ({j: dict(v) for j, v in getattr(self.bridge, 'feedback', {}).items()}
                              if self.bridge.active else {})

    def _pause_tracking(self):
        """Halt a brief dropout without rebuilding a prepared legacy controller.

        Only fresh, valid captures renew the existing visual lease. Invalid
        frames cannot keep torque engaged indefinitely, even if still arriving.
        """
        if not self.bridge.active or not hasattr(self.bridge, 'pause_tracking'):
            return False
        self._check_ui_lease()
        if self._stop.is_set() or self._exit.is_set():
            return False
        frame, _ = self.tracker.snapshot()
        try:
            self.bridge.validate_frame(frame, monotonic())
        except TrackingUnavailable:
            pass
        else:
            self._tracking_valid_at = frame.timestamp
        if (self._tracking_valid_at is None or
                monotonic() - self._tracking_valid_at >= self.bridge.settings['frame_timeout_s']):
            return False
        if not self._tracking_paused:
            self.bridge.pause_tracking()
            self._tracking_paused = True
        self._set_status('Vision briefly interrupted; motion stopped. New targets will resume motion automatically.')
        return True

    def _run(self):
        next_tick = monotonic()
        try:
            while not self._exit.wait(max(0, next_tick - monotonic())):
                started = monotonic()
                next_tick = started + self.interval
                try:
                    if self._stop.is_set():
                        while not self._requests.empty():
                            self._requests.get_nowait()
                        with self._lock:
                            self._arming = False
                        self.bridge.stop()
                        self._tracking_paused = False
                        self._tracking_valid_at = None
                        self._stop.clear()
                        self._set_status('Following stopped / Torque released / Re-arm to resume')
                        continue
                    try:
                        hand = self._requests.get_nowait()
                    except queue.Empty:
                        hand = None
                    if hand is not None:
                        self.start_count += 1
                        self._tracking_paused = False
                        self._tracking_valid_at = None
                        try:
                            self._check_ui_lease()
                            frame, _ = self.tracker.snapshot()
                            self.bridge.arm(hand, frame, cancelled=self._arm_cancelled)
                            if hasattr(self.bridge, 'prepare_tracking'):
                                self.bridge.prepare_tracking(self.tracker.snapshot, self._arm_cancelled)
                            self._check_ui_lease()
                        finally:
                            with self._lock:
                                self._arming = False
                        self._set_status('Following / Smoothing, speed limits and protection active')
                    if self.bridge.active:
                        self._check_ui_lease()
                        frame, _ = self.tracker.snapshot()
                        self.bridge.step(frame)
                        self._tracking_valid_at = frame.timestamp
                        if self._tracking_paused:
                            self.resume_count += 1
                            self._tracking_paused = False
                        if hasattr(self.bridge, 'status'):
                            self._set_status(self.bridge.status)
                except Exception as exc:
                    if isinstance(exc, TrackingUnavailable):
                        self.last_tracking_pause = str(exc)
                        try:
                            if self._pause_tracking():
                                continue
                        except Exception as pause_error:
                            exc = pause_error
                    self.fault = None if isinstance(exc, (TrackingUnavailable, FollowCancelled)) else str(exc)
                    self._set_status(str(exc))
                    try:
                        self.bridge.stop()
                        self._tracking_paused = False
                        self._tracking_valid_at = None
                        self._set_status(str(exc))
                    except Exception as stop_error:
                        self.fault = f'{exc}; {stop_error}'
                        self._set_status(f'{exc}; {stop_error}')
                        self._stop.set()
                finally:
                    self.loop_ms = (monotonic() - started) * 1000
        finally:
            with self._lock:
                self._arming = False
            try:
                self.bridge.stop()
            except Exception as exc:
                self._set_status(str(exc))
