"""Center confirmed joints once on connection through the legacy controller."""
import time
from dataclasses import dataclass

from .commissioning import limit_store_path
from .manual_limits import direction_path
from .legacy_control import LegacyLimits, bus_for
from .legacy_motion import StepController
from .motor_poses import PoseValidationError, pose_path, resolve_calibrated_pose, resolve_pose, validate_motors
from .motion_speed import load_action_speed, target_brake_distance

def recovery_target(limits, mid, position):
    """Return the confirmed midpoint; out-of-range feedback retreats inward."""
    if not limits.ready(mid):
        return None
    start, span = limits.arc_for(mid, limits.directions)
    # Keep the existing boundary policy: large/unexplained overruns stay locked.
    limits.distance_to_limit(position, 1, (start, span))
    return start, span, span / 2


class RecoveryCancelled(Exception):
    pass


class PoseTargetNotReached(RuntimeError):
    """Final pose mismatch; raised only through verified motion cleanup."""


@dataclass(frozen=True)
class PoseMotionResult:
    success: bool
    message: str


def recover_on_connect(hand, settings_path, cancelled, report, ui_alive=lambda: True, pose_id=None,
                       *, require_all=False, target_pose=None, source_paths=(), skip_unready=False, hold_s=0.0,
                       speed_cap=None, stage_fist=False):
    """Execute a bounded pose; strict callers receive a structured outcome.

    ``require_all`` is for game rounds: skipped motors fail preflight, and a
    cancelled or incompletely reached pose never counts as a successful throw.
    Existing connection/manual callers retain their string result behavior.
    """
    try:
        limits = LegacyLimits(hand, settings_path)
    except ValueError as exc:
        raise PoseValidationError(str(exc)) from exc
    if skip_unready and (require_all or target_pose is not None):
        raise PoseValidationError('Partial execution requires a manually selected saved pose')

    def resolve():
        try:
            if skip_unready:
                return resolve_calibrated_pose(hand, limits, pose_id)
            if target_pose is None:
                name, motors = resolve_pose(hand, limits, pose_id)
                return name, motors, []
            name, motors = target_pose
            return name, validate_motors(hand, limits, motors, check_signature=True), []
        except ValueError as exc:
            raise PoseValidationError(str(exc)) from exc

    pose_name, custom, blocked = resolve()
    if require_all and (not (pose_id or target_pose) or not custom):
        raise PoseValidationError('Game movement requires a complete saved pose')
    if custom == {}:
        if blocked:
            return f'{pose_name}: No motors moved / Skipped motors: ' + '; '.join(blocked)
        return 'No startup pose selected / No automatic movement'
    try:
        action_speed = load_action_speed(settings_path)
        if speed_cap is not None:
            action_speed = min(action_speed, speed_cap)
    except (OSError, ValueError) as exc:
        raise PoseValidationError(str(exc)) from exc
    bus = bus_for(hand, 'move_pose', pose_name)
    serial = bus.serial
    timeouts = serial.timeout, getattr(serial, 'write_timeout', None)
    paths = (limit_store_path(hand), direction_path(hand), settings_path,
             settings_path.with_name('servo_limits.json'), pose_path(hand)) + tuple(source_paths)
    def stamp():
        return tuple(p.read_bytes() if p.exists() else None for p in paths)
    original = stamp()
    pose_name, custom, blocked = resolve()
    joint_to_motor = hand.config.joint_to_motor_map
    thumb_motors = {mid for joint, mid in joint_to_motor.items() if joint.startswith('thumb_')}
    staged = bool(custom and (stage_fist or pose_name.strip().casefold() in ('rock', '握拳', '石头'))
                  and thumb_motors.intersection(map(int, custom)))
    if staged:
        flexion_motors = {str(mid) for joint, mid in joint_to_motor.items()
                          if joint.startswith(('index_', 'middle_', 'ring_', 'pinky_'))
                          and joint.endswith(('_mcp', '_pip'))}
        if len(flexion_motors) != 8 or not flexion_motors <= custom.keys():
            raise PoseValidationError('握拳需要四指的全部屈伸目标，才能在四指到位后收拇指。')
    strict = require_all or staged

    def check():
        if cancelled.is_set() or not ui_alive():
            raise RecoveryCancelled()
        if stamp() != original:
            raise RuntimeError('Limit records changed during connection recovery')

    class GuardedBus:
        def __init__(self):
            self.staging = True
            self.pending = {}

        def __getattr__(self, name):
            return getattr(bus, name)

        def sync_speed(self, ids, speed):
            if ids and speed:
                check()
                if self.staging:
                    self.pending.update({mid: speed for mid in ids})
                    return
            return bus.sync_speed(ids, speed)

        def launch(self):
            # Prepare every motor before starting any of them. Batch equal
            # signed speeds through the existing serial sync-write operation.
            self.staging = False
            for speed in sorted(set(self.pending.values())):
                check()
                bus.sync_speed([mid for mid, value in self.pending.items() if value == speed], speed)
            self.pending.clear()

    command_bus = GuardedBus()
    controllers, active = {}, {}
    plans, completed = [], []
    try:
        with hand.motor_client._bus_lock:
            serial.timeout, serial.write_timeout = .005, .2
            for mid in hand.config.motor_ids:
                check()
                if custom is not None and str(mid) not in custom:
                    continue
                if not limits.ready(mid):
                    blocked.append(f'{mid}: limits/direction unconfirmed')
                    continue
                position = bus.read_position(mid)
                try:
                    target = recovery_target(limits, mid, position)
                except ValueError as exc:
                    blocked.append(f'{mid}: {exc}')
                    continue
                if target is not None:
                    start, span, offset = target
                    if custom is not None:
                        offset = (custom[str(mid)]['position_counts'] - start) % 4096
                    plans.append((mid, (start, span, offset), action_speed))
        if strict and (len(plans) != len(custom) or (blocked and not skip_unready)):
            raise PoseValidationError('Saved pose cannot execute all motors: ' + '; '.join(blocked))
        if plans:
            hand.motor_client._stop_load_protection()
        phases = ([plan for plan in plans if plan[0] not in thumb_motors],
                  [plan for plan in plans if plan[0] in thumb_motors]) if staged else (plans,)
        for phase_index, phase in enumerate(phases):
            command_bus.staging = True
            phase_hold = hold_s if phase_index == len(phases) - 1 else 0.0
            settle_plans = plans if staged and phase_index == 1 else phase
            if staged:
                message = '握拳 1/2 · 收四指' if phase_index == 0 else '握拳 2/2 · 收拇指'
            else:
                message = f'Moving to {pose_name} / Motors move together / Esc to stop'
            if blocked:
                message += ' / Skipped motors: ' + '; '.join(blocked)
            if phase:
                report(message)
            for mid, (start, span, target), speed in phase:
                check()
                with hand.motor_client._bus_lock:
                    position = bus.read_position(mid)
                    limits.distance_to_limit(position, 1, (start, span))
                    offset = LegacyLimits.position_offset(position, (start, span))
                    if abs(target - offset) <= 3:
                        continue
                    if speed > 300 and abs(target - offset) <= target_brake_distance(speed):
                        speed = 60
                    sign = 1 if target > offset else -1
                    check()
                    controller = StepController(command_bus, limits)
                    controller.directions = dict(limits.directions)
                    controllers[mid] = controller
                    controller.start([mid], sign, continuous=True, speed=speed)
                    active[mid] = dict(start=start, span=span, target=target, sign=sign,
                                       position=position, progress=0)
            with hand.motor_client._bus_lock:
                command_bus.launch()
            started = time.monotonic()
            for sample in active.values():
                sample['progress'] = started
            while active:
                for mid, sample in list(active.items()):
                    check()
                    controller = controllers[mid]
                    start, span, target, sign = (sample[key] for key in ('start', 'span', 'target', 'sign'))
                    with hand.motor_client._bus_lock:
                        controller.poll()
                        position = bus.positions[mid]
                        offset = LegacyLimits.position_offset(position, (start, span))
                        if (target - offset) * sign <= 3:
                            if strict:
                                controller.halt()  # Hold torque while other fingers finish.
                            else:
                                controller.stop()
                            completed.append(mid)
                            del active[mid]
                            continue
                        if not controller.active:
                            raise RuntimeError(f'Motor {mid} stopped before the target')
                        if (abs(target - offset) <= target_brake_distance(controller.speed)
                                and controller.speed > 60 and mid not in controller.slowed):
                            controller.speed = 60
                            command_bus.sync_speed([mid], 60 * sign)
                    now = time.monotonic()
                    if position != sample['position']:
                        sample['position'], sample['progress'] = position, now
                    if now - sample['progress'] > 2 or now - started > 120:
                        raise RuntimeError(f'Motor {mid}: pose movement stalled or timed out')
                cancelled.wait(.005)
            if strict:
                if staged:
                    report(('握拳 1/2 · 确认四指到位' if phase_index == 0 else '握拳 2/2 · 确认拇指到位') + '…')
                else:
                    report(f'{pose_name}：等待整手稳定，必要时低速修正…')
                settle_deadline = time.monotonic() + 5 + phase_hold
                stable_since = None
                while True:
                    check()
                    errors = []
                    for mid, (start, span, target), _ in settle_plans:
                        check()
                        with hand.motor_client._bus_lock:
                            controller = controllers.get(mid)
                            if controller is not None:
                                controller.poll()
                            position = bus.read_position(mid)
                            limits.distance_to_limit(position, 1, (start, span))
                            error = target - LegacyLimits.position_offset(position, (start, span))
                            if abs(error) <= 8:
                                if controller is not None:
                                    controller.halt()
                                continue
                            detail = f'{mid}号：当前{position}，目标{round(start + target) % 4096}，差{abs(error):.0f}计数'
                            if staged and phase_index == 1 and mid not in thumb_motors:
                                raise PoseTargetNotReached('收拇指时四指偏离目标，已停止：' + detail)
                            errors.append(detail)
                            if controller is None:
                                controller = controllers[mid] = StepController(command_bus, limits)
                                controller.directions = dict(limits.directions)
                            sign = 1 if error > 0 else -1
                            if controller.active and controller.direction != sign:
                                controller.halt()
                            if not controller.active:
                                controller.start([mid], sign, continuous=True, speed=30)
                    now = time.monotonic()
                    if errors:
                        stable_since = None
                    elif stable_since is None:
                        stable_since = now
                    elif now - stable_since >= .2 + phase_hold:
                        break
                    if now >= settle_deadline:
                        detail = '；'.join(errors) or '位置已到达，但尚未连续稳定0.2秒'
                        raise PoseTargetNotReached('姿态稳定修正超过5秒，未完成：' + detail)
                    cancelled.wait(.02)
    except RecoveryCancelled:
        message = 'Recovery cancelled / Motion stopped'
        return PoseMotionResult(False, message) if require_all else message
    except PoseTargetNotReached as exc:
        if staged and not require_all:
            return str(exc)
        raise
    finally:
        with hand.motor_client._bus_lock:
            try:
                bus.action = 'release_torque'
                errors = []
                # Attempt to stop every motor even if one communication fails.
                for mid, controller in controllers.items():
                    try:
                        controller.stop()
                    except Exception as exc:
                        errors.append(f'{mid}: {exc}')
                if errors:
                    raise RuntimeError('Pose stop unconfirmed: ' + '; '.join(errors))
            finally:
                serial.timeout, serial.write_timeout = timeouts
    result = (f'Moved to {pose_name}: ' + ', '.join(map(str, completed))) if completed else f'{pose_name}: No motors moved'
    if blocked:
        result += ' / Skipped motors: ' + '; '.join(blocked)
    return PoseMotionResult(True, result) if require_all else result
