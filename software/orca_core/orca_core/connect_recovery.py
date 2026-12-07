"""Center confirmed joints once on connection through the legacy controller."""
import time

from .commissioning import limit_store_path
from .manual_limits import direction_path
from .legacy_control import LegacyLimits, bus_for
from .legacy_motion import StepController, TORQUE
from .motor_poses import pose_path, resolve_pose

RECOVERY_SPEED = 180


def recovery_target(limits, mid, position):
    """Return the confirmed travel midpoint for an in-range or nearby position."""
    if not limits.ready(mid):
        return None
    start, span = limits.arc_for(mid, limits.directions)
    # Keep the existing boundary policy: large/unexplained overruns stay locked.
    limits.distance_to_limit(position, 1, (start, span))
    return start, span, span / 2


class RecoveryCancelled(Exception):
    pass


def recover_on_connect(hand, settings_path, cancelled, report, ui_alive=lambda: True, pose_id=None):
    limits = LegacyLimits(hand, settings_path)
    pose_name, custom = resolve_pose(hand, limits, pose_id)
    if custom == {}:
        return 'No startup pose selected / No automatic movement'
    bus = bus_for(hand)
    serial = bus.serial
    timeouts = serial.timeout, getattr(serial, 'write_timeout', None)
    paths = (limit_store_path(hand), direction_path(hand), settings_path,
             settings_path.with_name('servo_limits.json'), pose_path(hand))
    def stamp():
        return tuple(p.read_bytes() if p.exists() else None for p in paths)
    original = stamp()
    pose_name, custom = resolve_pose(hand, limits, pose_id)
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
    plans, blocked, completed = [], [], []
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
                    speed = RECOVERY_SPEED
                    if custom is not None:
                        offset = (custom[str(mid)]['position_counts'] - start) % 4096
                        speed = custom[str(mid)]['speed_counts_s']
                    plans.append((mid, (start, span, offset), speed))
        if plans:
            hand.motor_client._stop_load_protection()
            report(f'Moving to {pose_name} / Motors move together / Esc to stop')
        for mid, (start, span, target), speed in plans:
            check()
            with hand.motor_client._bus_lock:
                position = bus.read_position(mid)
                limits.distance_to_limit(position, 1, (start, span))
                offset = (position - start) % 4096
                if offset > span and 4096 - offset <= limits.ENDPOINT_TOLERANCE:
                    offset -= 4096
                if abs(target - offset) <= 3:
                    continue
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
                    offset = (position - start) % 4096
                    if offset > span and 4096 - offset <= limits.ENDPOINT_TOLERANCE:
                        offset -= 4096
                    if (target - offset) * sign <= 3:
                        controller.stop()
                        bus.verify_byte(mid, TORQUE, 0)
                        completed.append(mid)
                        del active[mid]
                        continue
                    if not controller.active:
                        raise RuntimeError(f'Motor {mid} stopped before the target')
                    if abs(target - offset) <= 35 and controller.speed > 60 and mid not in controller.slowed:
                        controller.speed = 60
                        command_bus.sync_speed([mid], 60 * sign)
                now = time.monotonic()
                if position != sample['position']:
                    sample['position'], sample['progress'] = position, now
                if now - sample['progress'] > 2 or now - started > 120:
                    raise RuntimeError(f'Motor {mid}: pose movement stalled or timed out')
            cancelled.wait(.005)
    except RecoveryCancelled:
        return 'Recovery cancelled / Motion stopped'
    finally:
        with hand.motor_client._bus_lock:
            try:
                errors = []
                # Attempt to stop every motor even if one communication fails.
                for mid, controller in controllers.items():
                    try:
                        controller.stop()
                    except Exception as exc:
                        errors.append(f'{mid}: {exc}')
                for mid, controller in controllers.items():
                    if mid in controller.modified:
                        try:
                            bus.verify_byte(mid, TORQUE, 0)
                        except Exception as exc:
                            errors.append(f'{mid}: {exc}')
                if errors:
                    raise RuntimeError('Pose stop unconfirmed: ' + '; '.join(errors))
            finally:
                serial.timeout, serial.write_timeout = timeouts
    result = (f'Moved to {pose_name}: ' + ', '.join(map(str, completed))) if completed else f'{pose_name}: No motors moved'
    if blocked:
        result += ' / Skipped motors: ' + '; '.join(blocked)
    return result
