"""Guarded STS joint-space bridge and an independent camera-loss watchdog."""
import math
import queue
import threading

from ..hardware.motor_load_protection import LoadProtectionConfig
from ..utils.timing import monotonic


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
            raise ValueError('手部丢失或画面过期，跟随已停止；恢复后需手动重新启用')
        if not math.isfinite(frame.confidence) or frame.confidence < self.settings['min_confidence'] or frame.side not in ('Left', 'Right') or (self.side is not None and frame.side != self.side):
            raise ValueError('手部身份或置信度改变，跟随已停止')
        if set(frame.targets) != set(self.settings['joint_mapping']) or not all(math.isfinite(v) for v in frame.targets.values()):
            raise ValueError('视觉目标角度无效')

    def arm(self, hand, frame, cancelled=lambda: False):
        if self.hand is not None:
            raise ValueError('请先停止当前跟随并确认扭矩已撤销')
        self.side = None
        self.validate_frame(frame, monotonic())
        hardware = self.settings['hardware']
        if hardware.get('confirmed') is not True:
            raise ValueError('尚未确认实机标定：请先填写 vision_teleop.json 的 hardware 配置')
        if not hand.is_connected() or not hand.is_calibrated():
            raise ValueError('需要已连接且完成手动标定的机械手')
        if self.settings.get('source') == 'upstream' and getattr(hand.config, 'type', '') != frame.side.lower():
            raise ValueError('上游左右手模型与实机配置不一致')
        client = hand.motor_client
        if client.motor_type != 'sts3215':
            raise ValueError('当前关节控制仅配置了 STS3215')
        profiles = {int(mid): LoadProtectionConfig(**values) for mid, values in hardware['load_protection'].items()}
        limits = {int(mid): tuple(pair) for mid, pair in hardware['position_limits_counts'].items()}
        if set(profiles) != set(client.motor_ids) or set(limits) != set(client.motor_ids):
            raise ValueError('每个电机都需要已标定的电流保护和带余量的位置软限位')
        for low, high in limits.values():
            if type(low) is not int or type(high) is not int or not 0 <= low < high <= 4095:
                raise ValueError('位置软限位必须是 0..4095 内不跨零的整数区间')
        torque, speed = hardware['torque_limit_raw'], hardware['position_speed_counts_s']
        if type(torque) is not int or not 1 <= torque <= 1000 or type(speed) is not int or not 1 <= speed <= 32766:
            raise ValueError('需指定有效的扭矩百分比上限及非零电机速度')
        current = hand.get_joint_position().as_dict()
        joints = self.settings['joint_mapping']
        if not set(joints) <= set(hand.config.joint_to_motor_map):
            raise ValueError('所选关节与机械手配置不一致')
        bounds = {}
        for joint, mapping in joints.items():
            low, high = hand.effective_joint_roms_dict[joint]
            low, high = max(low, mapping['min_deg']), min(high, mapping['max_deg'])
            value = current.get(joint)
            if not all(math.isfinite(v) for v in (low, high)) or low >= high or value is None or not math.isfinite(value) or not low <= value <= high:
                raise ValueError(f'{joint} 当前角度不在已确认的控制范围内')
            bounds[joint] = (low, high)
        motor_ids = [hand.config.joint_to_motor_map[joint] for joint in joints]
        state = client.read_position_velocity_current()
        if not client.last_read_ok:
            raise ValueError('电机反馈无效，无法启用关节控制')
        positions = dict(zip(client.motor_ids, state.position))
        for mid, position in positions.items():
            counts = position * 4096 / (2 * math.pi)
            if not math.isfinite(counts) or not limits[mid][0] <= counts <= limits[mid][1]:
                raise ValueError(f'电机 {mid} 当前不在带余量的软限位内')
        self.hand, self.motor_ids = hand, motor_ids
        try:
            if hand.disable_torque(motor_ids):
                raise RuntimeError('撤销扭矩未获确认')
            hand.set_control_mode('position', motor_ids)
            client.set_position_limits_counts(limits)
            existing = client.load_protection_configs
            if existing and existing != profiles:
                raise ValueError('已有负载保护与配置不一致，请重新连接后再启用')
            if not existing:
                client.enable_load_protection(profiles)
            if client.load_faults:
                raise ValueError('电机保护已锁定，禁止关节控制')
            client.write_torque_limit(motor_ids, [torque] * len(motor_ids))
            client.write_profile_velocity(motor_ids, [speed] * len(motor_ids))
            # Preload measured positions before torque-on; never reuse an old goal.
            client.write_desired_pos(motor_ids, [positions[mid] for mid in motor_ids])
            self.validate_frame(frame, monotonic())
            if cancelled():
                raise ValueError('跟随启动已取消')
            if hand.enable_torque(motor_ids):
                raise RuntimeError('使能扭矩未获全部确认')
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
            raise ValueError('连接中断或电机保护锁定，跟随已停止')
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
                raise RuntimeError('撤销跟随电机扭矩未获确认，正在重试')
            self.hand = None


class FollowWorker:
    """Motor loop independent of camera inference; missing frames disarm it."""

    def __init__(self, tracker, settings, *, ui_timeout_s=None):
        if ui_timeout_s is not None and (not math.isfinite(ui_timeout_s) or ui_timeout_s <= 0):
            raise ValueError('界面心跳超时必须为有限正数')
        self.tracker = tracker
        self.bridge = FollowBridge(settings)
        self.interval = 1 / settings['command_hz']
        self._requests = queue.Queue(maxsize=1)
        self._stop = threading.Event()
        self._exit = threading.Event()
        self._lock = threading.Lock()
        self._ui_timeout_s = ui_timeout_s
        self._ui_heartbeat = monotonic()
        self._arming = False
        self._status = '仅预览 · 不发送电机指令'
        self._thread = threading.Thread(target=self._run, daemon=True, name='orca-vision-follow')
        self._thread.start()

    def snapshot(self):
        with self._lock:
            return self._status

    def arm(self, hand):
        with self._lock:
            if self._exit.is_set():
                raise ValueError('视觉控制已关闭')
            if self._arming or self.bridge.active or self.bridge.hand is not None:
                raise ValueError('跟随已启用或正在启动')
            if self._stop.is_set():
                raise ValueError('正在撤销扭矩，请稍后再启用')
            self._arming = True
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
            raise ValueError('界面响应超时，跟随已停止；请手动重新启用')

    def _arm_cancelled(self):
        self._check_ui_lease()
        return self._stop.is_set() or self._exit.is_set()

    def stop(self):
        self._stop.set()

    def close(self):
        self._exit.set()
        self._thread.join(timeout=5)
        if self._thread.is_alive() or self.bridge.hand is not None:
            raise RuntimeError('视觉控制尚未确认停止，请检查设备后重试')

    def _set_status(self, message):
        with self._lock:
            self._status = message

    def _run(self):
        try:
            while not self._exit.wait(self.interval):
                try:
                    if self._stop.is_set():
                        while not self._requests.empty():
                            self._requests.get_nowait()
                        with self._lock:
                            self._arming = False
                        self.bridge.stop()
                        self._stop.clear()
                        self._set_status('跟随已停止 · 电机扭矩已撤销，恢复需重新启用')
                        continue
                    try:
                        hand = self._requests.get_nowait()
                    except queue.Empty:
                        hand = None
                    if hand is not None:
                        try:
                            self._check_ui_lease()
                            frame, _ = self.tracker.snapshot()
                            self.bridge.arm(hand, frame, cancelled=self._arm_cancelled)
                            self._check_ui_lease()
                        finally:
                            with self._lock:
                                self._arming = False
                        self._set_status('实机跟随中 · 平滑、限速和多重限位已启用')
                    if self.bridge.active:
                        self._check_ui_lease()
                        frame, _ = self.tracker.snapshot()
                        self.bridge.step(frame)
                except Exception as exc:
                    self._set_status(str(exc))
                    try:
                        self.bridge.stop()
                    except Exception as stop_error:
                        self._set_status(f'{exc}；{stop_error}')
                        self._stop.set()
        finally:
            with self._lock:
                self._arming = False
            try:
                self.bridge.stop()
            except Exception as exc:
                self._set_status(str(exc))
