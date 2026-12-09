"""Center confirmed joints once on connection through the legacy controller."""
import time
from dataclasses import dataclass

from .commissioning import limit_store_path
from .manual_limits import direction_path
from .legacy_control import LegacyLimits, bus_for
from .legacy_motion import StepController
from .motor_poses import (PoseValidationError, canonical_pose_name, pose_display_name, pose_path,
                          resolve_calibrated_pose, resolve_pose, validate_motors)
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
                       speed_cap=None, stage_fist=False, stage_open=False):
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
    chosen = {int(mid) for mid in custom} if custom is not None else set()
    name = canonical_pose_name(pose_name)
    display_name = pose_display_name(pose_name) if name == 'rock' else pose_name
    closing_label = pose_display_name(pose_name)
    named_grasp = stage_fist or name in ('rock', 'power_grasp', 'pinch', 'spread_grasp')
    named_open = stage_open or name in ('paper', 'naturally open', '自然张开')
    flexion_motors = {mid for joint, mid in joint_to_motor.items()
                      if joint.startswith(('index_', 'middle_', 'ring_', 'pinky_'))
                      and joint.endswith(('_mcp', '_pip'))}
    if ((stage_fist or name in ('rock', 'power_grasp')) and chosen & thumb_motors
            and (len(flexion_motors) != 8 or not flexion_motors <= chosen)):
        raise PoseValidationError(f'{closing_label}需要四指的全部屈伸目标，才能在四指过半后收拇指。')
    staged = False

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
            if self.staging and not speed:
                for mid in ids:
                    self.pending.pop(mid, None)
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
    positions, gates = {}, {}
    travel = {}

    def controller_for(mid):
        controller = controllers.get(mid)
        if controller is None:
            controller = StepController(command_bus, limits)
            controller.directions = dict(limits.directions)
            controllers[mid] = controller
        return controller

    def start_batch(batch, *, first=False):
        command_bus.staging = True
        new = {}
        for mid, (start, span, target), speed in batch:
            check()
            with hand.motor_client._bus_lock:
                position = bus.read_position(mid)
                offset = LegacyLimits.position_offset(position, (start, span))
                positions[mid] = offset
                if abs(target - offset) <= 3:
                    continue
                if speed > 300 and abs(target - offset) <= target_brake_distance(speed):
                    speed = 60
                sign = 1 if target > offset else -1
                controller = controller_for(mid)
                check()
                controller.start([mid], sign, continuous=True, speed=speed)
                baseline = controller.start_positions.get(mid, bus.positions[mid])
                origin = LegacyLimits.position_offset(baseline, (start, span))
                positions[mid] = origin
                if (target - origin) * sign <= 3:
                    controller.halt()
                    completed.append(mid)
                    continue
                if first and staged and mid in gate_motors:
                    gates[mid] = ((origin + target) / 2, sign)
                new[mid] = dict(start=start, span=span, target=target, sign=sign, position=baseline)
        with hand.motor_client._bus_lock:
            command_bus.launch()
        started = time.monotonic()
        for sample in new.values():
            sample.update(progress=started, deadline=started + 120)
        active.update(new)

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
                    travel[mid] = offset - LegacyLimits.position_offset(position, (start, span))
                    plans.append((mid, (start, span, offset), action_speed))
        thumb_present = bool(thumb_motors & travel.keys())
        flexion_present = bool(flexion_motors & travel.keys())
        thumb_moves = any(abs(travel[mid]) > 3 for mid in thumb_motors & travel.keys())
        fingers_close = any(
            travel[mid] * (1 if limits.directions[mid] == 'Inward' else -1) > 3
            for mid in flexion_motors & travel.keys()
            if set(limits.endpoints[mid]) == {'Inward', 'Outward'}
        )
        opening = bool(named_open and thumb_present and travel.keys() - thumb_motors)
        closing = not opening and thumb_present and flexion_present and (named_grasp or (thumb_moves and fingers_close))
        staged = opening or closing
        gate_motors = thumb_motors if opening else flexion_motors
        strict = require_all or staged
        if strict and ((custom is not None and len(plans) != len(custom)) or (blocked and not skip_unready)):
            raise PoseValidationError('Saved pose cannot execute all motors: ' + '; '.join(blocked))
        if plans:
            hand.motor_client._stop_load_protection()
        first, deferred = (plans, [])
        if staged:
            first = [plan for plan in plans if (plan[0] in thumb_motors) == opening]
            deferred = [plan for plan in plans if (plan[0] in thumb_motors) != opening]
            # Set up the second batch at zero speed before the first one moves.
            # At the halfway point only fresh position checks and starts remain.
            for mid, (start, span, target), _ in deferred:
                check()
                with hand.motor_client._bus_lock:
                    position = bus.read_position(mid)
                    if abs(target - LegacyLimits.position_offset(position, (start, span))) > 3:
                        controller_for(mid).prepare([mid])
        message = ('张手 1/2 · 打开拇指' if opening else f'{closing_label} 1/2 · 收四指') if staged else (
            f'Moving to {display_name} / Motors move together / Esc to stop')
        if blocked:
            message += ' / Skipped motors: ' + '; '.join(blocked)
        if first:
            report(message)
        start_batch(first, first=True)
        while active or deferred:
            for mid, sample in list(active.items()):
                check()
                controller = controllers[mid]
                start, span, target, sign = (sample[key] for key in ('start', 'span', 'target', 'sign'))
                with hand.motor_client._bus_lock:
                    controller.poll()
                    position = bus.positions[mid]
                    offset = LegacyLimits.position_offset(position, (start, span))
                    positions[mid] = offset
                    if (target - offset) * sign <= 3:
                        if strict:
                            controller.halt()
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
                if now - sample['progress'] > 2 or now > sample['deadline']:
                    raise RuntimeError(f'Motor {mid}: pose movement stalled or timed out')
            if deferred and all((positions[mid] - half) * sign >= 0 for mid, (half, sign) in gates.items()):
                for mid, (start, span, _), _ in first:
                    if mid in gates and mid not in active:
                        check()
                        with hand.motor_client._bus_lock:
                            position = bus.read_position(mid)
                        positions[mid] = LegacyLimits.position_offset(position, (start, span))
                if all((positions[mid] - half) * sign >= 0 for mid, (half, sign) in gates.items()):
                    report('张手 2/2 · 拇指过半，打开四指' if opening else f'{closing_label} 2/2 · 四指过半，收拇指')
                    start_batch(deferred)
                    deferred = []
            if deferred and not active:
                raise PoseTargetNotReached('第一阶段未达到一半，第二阶段未启动。')
            if active:
                cancelled.wait(.005)
        if strict:
            report(f'{display_name}：等待整手稳定，必要时低速修正…')
            settle_deadline = time.monotonic() + 5 + hold_s
            stable_since = None
            while True:
                check()
                errors = []
                for mid, (start, span, target), _ in plans:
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
                        errors.append(f'{mid}号：当前{position}，目标{round(start + target) % 4096}，差{abs(error):.0f}计数')
                        controller = controller_for(mid)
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
                elif now - stable_since >= .2 + hold_s:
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
    result = (f'Moved to {display_name}: ' + ', '.join(map(str, completed))) if completed else f'{display_name}: No motors moved'
    if blocked:
        result += ' / Skipped motors: ' + '; '.join(blocked)
    return PoseMotionResult(True, result) if require_all else result
