"""RPS uses saved, calibrated motor poses through the existing motion worker."""
import time
import uuid

from .legacy_control import LegacyLimits
from .motor_poses import PoseValidationError, canonical_pose_name, read_poses, validate_motors


_NAMES = {'rock': 'Rock', 'paper': 'Paper', 'scissors': 'Scissors'}


def load_game_poses(hand, settings_path):
    """Resolve all three complete poses without touching the motor bus."""
    required = {str(mid) for joint, mid in hand.config.joint_to_motor_map.items() if joint != 'wrist'}
    if not required:
        raise ValueError('The current configuration has no finger motors available for the game')
    matches = {}
    for pose_id, pose in read_poses(hand)['poses'].items():
        name = pose.get('name', '') if isinstance(pose, dict) else ''
        label = _NAMES.get(canonical_pose_name(name))
        if label is None:
            continue
        if label in matches:
            raise ValueError(f"""The pose name {label} is duplicated. Remove duplicate poses in settings so names are unique.""")
        matches[label] = (pose_id, pose)
    missing = [label for label in ('Rock', 'Paper', 'Scissors') if label not in matches]
    if missing:
        raise ValueError('Position the hand and save these poses first: ' + ', '.join(missing))
    limits = LegacyLimits(hand, settings_path)
    result = {}
    for label, (pose_id, pose) in matches.items():
        motors = validate_motors(hand, limits, pose.get('motors'), check_signature=True)
        missing_motors = required - motors.keys()
        if missing_motors:
            raise ValueError(f"""{label} is missing these finger motors: """ + ', '.join(sorted(missing_motors, key=int)))
        result[label] = pose_id
    return result


class GamePoseTasks:
    """Mixin for ConnectionController; its existing worker owns every move.

    Results are keyed by an unguessable per-request token and are published
    only after recovery cleanup finishes. A new request cannot reuse an old
    task's success. No initialization or additional worker thread is needed.
    """
    def move_game_pose(self, pose_id=None):
        """Run the robot's throw, or return to the startup pose when no ID is supplied."""
        from .connect_recovery import recover_on_connect, PoseTargetNotReached
        returning = pose_id is None
        with self._lock:
            if self.state != 'connected' or self.hand is None or self.recovery_settings is None:
                raise ValueError('Connect the hand and wait for it to stop first.')
            token = uuid.uuid4().hex
            self._game_task_token, self._game_task_result = token, None

        def publish(success, message):
            with self._lock:
                if self._game_task_token == token:
                    success = bool(success and not self._recovery_cancel.is_set()
                                   and self.state == 'recovering')
                    self._game_task_result = dict(success=success, message=message)

        def move(hand):
            try:
                if returning:
                    selected = read_poses(hand)['startup']
                    if selected is None:
                        raise PoseValidationError('Set the default pose with Use on connection in Joints and poses')
                else:
                    try:
                        poses = load_game_poses(hand, self.recovery_settings)
                    except ValueError as exc:
                        raise PoseValidationError(str(exc)) from exc
                    if pose_id not in poses.values():
                        raise PoseValidationError('The selected game pose changed. Restart the round')
                    selected = pose_id
                result = recover_on_connect(
                    hand, self.recovery_settings, self._recovery_cancel, self._report_recovery,
                    ui_alive=lambda: self._ui_timeout is None or time.monotonic() - self._heartbeat <= self._ui_timeout,
                    pose_id=selected, require_all=True)
                publish(result.success, result.message)
                return result.message
            except PoseTargetNotReached as exc:
                # recover_on_connect verified torque release in its finally.
                # This unsuccessful throw need not destroy the connection.
                publish(False, str(exc))
                return str(exc) if returning else str(exc) + '; this round is not scored. You can start another round'
            except Exception as exc:
                publish(False, str(exc))
                raise

        try:
            self._begin_pose_task(move, 'Returning to default pose...' if returning else 'Executing the game pose...')
        except Exception:
            with self._lock:
                if self._game_task_token == token:
                    self._game_task_token, self._game_task_result = None, None
            raise
        return token

    def game_pose_result(self, token):
        with self._lock:
            if token != getattr(self, '_game_task_token', None):
                return None
            # The worker publishes before restoring the connection. Keep its
            # token owned by the page until that state transition finishes.
            if self.state == 'recovering':
                return None
            value = getattr(self, '_game_task_result', None)
            return dict(value) if value is not None else None
