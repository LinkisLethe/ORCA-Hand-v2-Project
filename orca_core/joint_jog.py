"""Joint-space jogging with the same calibrated limits as visual following."""
import copy
import math
import threading

from .utils.timing import monotonic
from .vision.follow import FollowBridge
from .vision.tracking import Frame


# UI names describe joints; motor IDs and signs come from the connected config.
JOINT_GROUPS = (
    ('食指', (('index_pip', '指尖弯曲'), ('index_mcp', '整体弯曲'), ('index_abd', '左右摆动'))),
    ('中指', (('middle_pip', '指尖弯曲'), ('middle_mcp', '整体弯曲'), ('middle_abd', '左右摆动'))),
    ('无名指', (('ring_pip', '指尖弯曲'), ('ring_mcp', '整体弯曲'), ('ring_abd', '左右摆动'))),
    ('小拇指', (('pinky_pip', '指尖弯曲'), ('pinky_mcp', '整体弯曲'), ('pinky_abd', '左右摆动'))),
    ('大拇指', (('thumb_dip', '指尖弯曲'), ('thumb_mcp', '中节弯曲'),
                ('thumb_cmc', '根部弯曲'), ('thumb_abd', '根部侧摆'))),
    ('手腕', (('wrist', '手腕活动（≤180°）'),)),
)
JOINT_LABELS = {joint: f'{finger} · {name}' for finger, joints in JOINT_GROUPS for joint, name in joints}


def wrist_bounds(settings, motor_map):
    if motor_map.get('wrist') != 1:
        raise ValueError('手腕必须在手部配置中映射到 1 号电机')
    wrist = settings.get('manual_wrist', {})
    if not isinstance(wrist, dict):
        raise ValueError('手腕标定配置格式无效')
    if wrist.get('confirmed') is not True:
        raise ValueError('手腕端点尚未测量确认，1 号电机保持锁定；请先单独选择手指')
    bounds = wrist.get('joint_limits_deg')
    if not isinstance(bounds, (list, tuple)) or len(bounds) != 2:
        raise ValueError('请填写手腕实测关节角度范围 joint_limits_deg')
    low, high = bounds
    if any(isinstance(v, bool) or not isinstance(v, (int, float)) or not math.isfinite(v) for v in bounds):
        raise ValueError('手腕角度范围必须是有限数值')
    if not 0 < high - low <= 180:
        raise ValueError('手腕有效行程必须大于 0° 且不超过半圈（180°）')
    return low, high


class JogBridge(FollowBridge):
    def validate_frame(self, frame, now):
        # Manual startup has no camera frame; this timestamp bounds the period
        # between the operator's arm request and enabling torque.
        if not 0 <= now - frame.timestamp <= self.settings['frame_timeout_s']:
            raise ValueError('手动控制启动超时，未继续使能，请重试')

    def arm_joints(self, hand, joints, cancelled=lambda: False):
        if not joints or len(set(joints)) != len(joints) or not set(joints) <= set(JOINT_LABELS):
            raise ValueError('请选择有效的手指或手腕关节')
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
            raise ValueError('单次关节变化必须在 ±1° 内')
        if not self.active or not self.hand.is_connected() or self.hand.motor_client.load_faults:
            raise ValueError('控制未启用、连接中断或电机保护已锁定')
        targets = {joint: min(self.bounds[joint][1], max(self.bounds[joint][0], value + delta))
                   for joint, value in self.targets.items()}
        self.hand.set_joint_positions(targets)
        self.targets = targets

    def hold(self):
        if not self.active:
            return
        if not self.hand.is_connected() or self.hand.motor_client.load_faults:
            raise ValueError('连接中断或电机保护已锁定')
        positions = self.hand.get_joint_position().as_dict()
        if not self.hand.motor_client.last_read_ok:
            raise ValueError('电机反馈失效，停止手动控制')
        targets = {}
        for joint in self.targets:
            value = positions[joint]
            low, high = self.bounds[joint]
            if not math.isfinite(value) or not low <= value <= high:
                raise ValueError('当前位置超出已标定关节范围')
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
        self._status = '正在检查标定与保护配置…'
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
            raise ValueError('请选择 1–15°/s 的微调速度')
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
            raise RuntimeError('手动控制尚未确认停止，请检查设备')

    def _publish(self, message):
        with self._lock:
            self._status, self._active = message, self.bridge.active
            self._targets = dict(self.bridge.targets)

    def _run(self):
        message = '手动控制已停止 · 扭矩已撤销'
        try:
            self.bridge.arm_joints(self._hand, self._joints, self._stop.is_set)
            self._publish('已启用 · 短按单步 1°，长按连续调整；松开停止连续调整')
            continuous_press = None
            while not self._stop.wait(0.05):
                now = monotonic()
                with self._lock:
                    stamp, direction, speed, press = self._heartbeat, self._direction, self._speed, self._press_id
                    pressed_at, pending = self._pressed_at, self._pending_step
                    self._pending_step = None
                if now - stamp > 0.35:
                    raise ValueError('界面响应超时，已停止控制')
                if not self._hand.is_connected() or self._hand.motor_client.load_faults:
                    raise ValueError('连接中断或电机保护已锁定；需检查后重新连接')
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
                self._publish('已启用 · 短按单步；松开停止连续调整；Esc 撤销扭矩')
        except Exception as exc:
            message = str(exc)
        finally:
            self._clear_intent()
            try:
                self.bridge.stop()
            except Exception as exc:
                message += f'；{exc}'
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
