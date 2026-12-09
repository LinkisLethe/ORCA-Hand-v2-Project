"""RPS uses saved, calibrated motor poses through the existing motion worker."""
import time
import uuid

from .legacy_control import LegacyLimits
from .motor_poses import PoseValidationError, read_poses, validate_motors


_NAMES = {'rock': 'Rock', 'paper': 'Paper', 'scissors': 'Scissors',
          '石头': 'Rock', '布': 'Paper', '剪刀': 'Scissors'}


def load_game_poses(hand, settings_path):
    """Resolve all three complete poses without touching the motor bus."""
    required = {str(mid) for joint, mid in hand.config.joint_to_motor_map.items() if joint != 'wrist'}
    if not required:
        raise ValueError('当前配置没有可用于游戏的手指电机')
    matches = {}
    for pose_id, pose in read_poses(hand)['poses'].items():
        name = pose.get('name', '') if isinstance(pose, dict) else ''
        label = _NAMES.get(name.strip().casefold()) if isinstance(name, str) else None
        if label is None:
            continue
        if label in matches:
            raise ValueError(f'{label} 有多个同名姿态，请在姿态设置中保留唯一名称')
        matches[label] = (pose_id, pose)
    missing = [label for label in ('Rock', 'Paper', 'Scissors') if label not in matches]
    if missing:
        raise ValueError('请先保存以下舵机姿态：' + '、'.join(missing))
    limits = LegacyLimits(hand, settings_path)
    result = {}
    for label, (pose_id, pose) in matches.items():
        motors = validate_motors(hand, limits, pose.get('motors'), check_signature=True)
        missing_motors = required - motors.keys()
        if missing_motors:
            raise ValueError(f'{label} 缺少手指电机：' + ', '.join(sorted(missing_motors, key=int)))
        result[label] = pose_id
    return result


class GamePoseTasks:
    """Mixin for ConnectionController; its existing worker owns every move.

    Results are keyed by an unguessable per-request token and are published
    only after recovery cleanup finishes. A new request cannot reuse an old
    task's success. No initialization or additional worker thread is needed.
    """
    def move_game_pose(self, pose_id):
        from .connect_recovery import recover_on_connect, PoseTargetNotReached
        with self._lock:
            if self.state != 'connected' or self.hand is None or self.recovery_settings is None:
                raise ValueError('请先连接机械手，并等待当前动作结束')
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
                try:
                    poses = load_game_poses(hand, self.recovery_settings)
                except ValueError as exc:
                    raise PoseValidationError(str(exc)) from exc
                if pose_id not in poses.values():
                    raise PoseValidationError('所选游戏姿态已更改，请重新开始本局')
                result = recover_on_connect(
                    hand, self.recovery_settings, self._recovery_cancel, self._report_recovery,
                    ui_alive=lambda: self._ui_timeout is None or time.monotonic() - self._heartbeat <= self._ui_timeout,
                    pose_id=pose_id, require_all=True)
                publish(result.success, result.message)
                return result.message
            except PoseTargetNotReached as exc:
                # recover_on_connect verified torque release in its finally.
                # This unsuccessful throw need not destroy the connection.
                publish(False, str(exc))
                return str(exc) + '；本局不计分，可以重新开局'
            except Exception as exc:
                publish(False, str(exc))
                raise

        try:
            self._begin_pose_task(move, '正在执行游戏出拳姿态…')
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
