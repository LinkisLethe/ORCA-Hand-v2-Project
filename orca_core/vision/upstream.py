"""Private pipe receiver for the isolated upstream teleop process."""
import base64
import copy
import io
import json
import math
import os
from pathlib import Path
import subprocess
import sys
import threading
import uuid

from .tracking import Frame, map_angles
from ..utils.timing import monotonic
from ..utils.process_lifetime import contain_process_tree


FINGER_JOINTS = frozenset({'thumb_cmc', 'thumb_abd', 'thumb_mcp', 'thumb_dip'} |
                        {f'{finger}_{joint}' for finger in ('index', 'middle', 'ring', 'pinky')
                         for joint in ('abd', 'mcp', 'pip')})
MAX_PACKET = 1_000_000


class PacketDecoder:
    """Reject wrong sessions, replays, stale captures and invalid joint sets."""
    def __init__(self, session, side, settings):
        self.session, self.side, self.settings = session, side, settings
        self.sequence = -1

    def decode(self, packet, now=None):
        now = monotonic() if now is None else now
        if packet.get('protocol') != 1 or packet.get('session') != self.session:
            raise ValueError('上游通信协议或会话不匹配')
        if packet.get('kind') == 'status':
            return None, str(packet.get('message', ''))[:500]
        if packet.get('kind') != 'frame':
            raise ValueError('未知的上游数据类型')
        seq = packet.get('sequence')
        if type(seq) is not int or seq <= self.sequence:
            raise ValueError('上游数据序号重复或倒退')
        self.sequence = seq
        stamp = packet.get('captured_s')
        if isinstance(stamp, bool) or not isinstance(stamp, (int, float)) or not math.isfinite(stamp):
            raise ValueError('上游采集时间无效')
        if not 0 <= now - stamp <= self.settings['frame_timeout_s']:
            return None, '上游识别或重定向延迟过大，已拒绝过期角度'
        if packet.get('side') != self.side or packet.get('unit') != 'deg':
            raise ValueError('上游左右手或角度单位不匹配')
        confidence = packet.get('confidence')
        if isinstance(confidence, bool) or not isinstance(confidence, (int, float)) or not math.isfinite(confidence) or not 0 <= confidence <= 1:
            raise ValueError('上游识别置信度无效')
        targets = packet.get('targets')
        if targets is not None:
            if not isinstance(targets, dict) or set(targets) != FINGER_JOINTS:
                raise ValueError('上游关节集合不匹配；仅接受 16 个手指关节')
            if any(isinstance(v, bool) or not isinstance(v, (int, float)) or not math.isfinite(v) or abs(v) > 360
                   for v in targets.values()):
                raise ValueError('上游包含无效关节角度')
            if confidence < self.settings['min_confidence']:
                targets = None
            elif self.settings.get('source') == 'upstream':
                targets = map_angles(targets, self.settings)
        rgb = None
        encoded = packet.get('jpeg')
        if encoded:
            from PIL import Image
            import numpy as np
            data = base64.b64decode(encoded, validate=True)
            if len(data) > 500_000:
                raise ValueError('上游图像过大')
            with Image.open(io.BytesIO(data)) as image:
                if image.width > 640 or image.height > 480:
                    raise ValueError('上游图像尺寸不匹配')
                rgb = np.array(image.convert('RGB'))
        message = str(packet.get('message', '上游重定向运行中'))[:500]
        return Frame(seq, stamp, rgb, targets, self.side, confidence, message), message


class UpstreamTracker:
    def __init__(self, settings, config_path):
        self.config_path = Path(config_path).resolve()
        self.config = json.loads(self.config_path.read_text(encoding='utf-8'))
        self.settings = copy.deepcopy(settings)
        self.settings['source'] = 'upstream'
        # Upstream already outputs calibrated joint coordinates in degrees.
        # Local hand ROM and motor limits remain authoritative for actuation.
        adjustments = self.config.get('joint_adjustments', {})
        if not isinstance(adjustments, dict) or not set(adjustments) <= FINGER_JOINTS:
            raise ValueError('上游关节修正包含未知关节')
        mappings = {}
        for joint in sorted(FINGER_JOINTS):
            entry = dict(gain=1.0, offset_deg=0.0, min_deg=-180.0, max_deg=180.0)
            update = adjustments.get(joint, {})
            if not isinstance(update, dict) or not set(update) <= set(entry):
                raise ValueError(f'{joint} 关节修正字段无效')
            entry.update(update)
            if any(isinstance(v, bool) or not isinstance(v, (int, float)) or not math.isfinite(v) for v in entry.values()):
                raise ValueError(f'{joint} 关节修正数值无效')
            if entry['gain'] == 0 or entry['min_deg'] >= entry['max_deg']:
                raise ValueError(f'{joint} 关节修正方向或范围无效')
            mappings[joint] = entry
        self.settings['joint_mapping'] = mappings
        self._lock = threading.Lock()
        self._process = None
        self._thread = None
        self._frame = None
        self._status = '上游 orca_teleop 未启动 · 独立 Conda 环境'
        self._stop = threading.Event()
        self.log_path = self.config_path.parent / '.cache' / 'upstream_teleop.log'

    def snapshot(self):
        with self._lock:
            return self._frame, self._status

    @property
    def running(self):
        return self._thread is not None and self._thread.is_alive()

    def python_path(self):
        local = self.config_path.parent / 'orca_environment.local.json'
        value = json.loads(local.read_text(encoding='utf-8')) if local.is_file() else {}
        prefix = Path(value.get('teleop_conda_prefix', Path(sys.prefix).parent / self.config['conda_environment']))
        if not (prefix / 'conda-meta').is_dir() or prefix.resolve() == Path(sys.prefix).resolve():
            raise ValueError('请配置独立的 orca_teleop Conda 环境（teleop_conda_prefix）')
        executable = prefix / ('python.exe' if os.name == 'nt' else 'bin/python')
        if not executable.is_file():
            raise FileNotFoundError(f'缺少上游环境解释器：{executable}')
        return executable

    def start(self, index=0, side='Right'):
        if self.running:
            raise ValueError('上游进程仍在运行或关闭中')
        if type(index) is not int or not 0 <= index <= 20 or side != 'Right':
            raise ValueError('此项目仅支持右手，请选择有效的摄像头编号')
        executable = self.python_path()
        if not (self.config_path.parent / self.config['models'][side]['urdf']).is_file():
            raise FileNotFoundError('上游模型不完整，请运行 scripts/setup_upstream_teleop.py')
        self._stop.clear()
        session = uuid.uuid4().hex
        decoder = PacketDecoder(session, side, self.settings)
        script = Path(__file__).resolve().parents[2] / 'scripts' / 'upstream_teleop_worker.py'
        command = [str(executable), '-I', '-X', 'utf8', '-u', str(script), '--settings', str(self.config_path),
                   '--session', session, '--side', side, '--camera', str(index),
                   '--confidence', str(self.settings['min_confidence'])]
        env = os.environ.copy()
        env.pop('PYTHONPATH', None)
        env.pop('PYTHONHOME', None)
        prefix = executable.parent
        env['PATH'] = os.pathsep.join(str(prefix / p) for p in ('', 'Library/bin', 'Scripts')) + os.pathsep + env.get('PATH', '')
        env['PYTHONUTF8'] = '1'
        # Contains children even when launched directly via python -m launcher.
        contain_process_tree()
        self.log_path.parent.mkdir(parents=True, exist_ok=True)
        with self.log_path.open('wb') as log:
            self._process = subprocess.Popen(command, cwd=executable.parent, env=env,
                                              stdin=subprocess.PIPE, stdout=subprocess.PIPE, stderr=log,
                                              creationflags=subprocess.CREATE_NO_WINDOW if os.name == 'nt' else 0)
        with self._lock:
            self._frame, self._status = None, '正在启动上游识别与 URDF 重定向…'
        self._thread = threading.Thread(target=self._read, args=(self._process, decoder), daemon=True,
                                        name='orca-upstream-receiver')
        self._thread.start()

    def _read(self, process, decoder):
        message = '上游进程已退出'
        try:
            while not self._stop.is_set():
                line = process.stdout.readline(MAX_PACKET + 1)
                if not line:
                    break
                if len(line) > MAX_PACKET or not line.endswith(b'\n'):
                    raise ValueError('上游数据包超限或不完整')
                frame, message = decoder.decode(json.loads(line))
                with self._lock:
                    self._frame, self._status = frame, message
            if not self._stop.is_set():
                code = process.wait(timeout=3)
                message = f'上游进程已退出（{code}）；日志：{self.log_path}'
        except Exception as exc:
            message = f'上游桥接已停止：{exc}'
        finally:
            with self._lock:
                self._frame, self._status = None, message
            if process.poll() is None:
                process.terminate()
            process.wait(timeout=5)
            process.stdout.close()
            process.stdin.close()

    def stop(self):
        self._stop.set()
        with self._lock:
            self._frame, self._status = None, '上游识别已停止'
        process = self._process
        if process is not None and process.poll() is None:
            try:
                process.stdin.write(b'stop\n')
                process.stdin.flush()
                process.wait(timeout=2)
            except (OSError, ValueError, subprocess.TimeoutExpired):
                if process.poll() is None:
                    process.terminate()
                    process.wait(timeout=5)
        if self._thread:
            self._thread.join(timeout=5)
        if self.running:
            raise RuntimeError('上游接收线程尚未退出')


def create_tracker(settings, settings_path):
    backend = settings.get('tracker_backend', 'local')
    if backend == 'upstream':
        return UpstreamTracker(settings, Path(settings_path).resolve().parent / 'upstream_teleop.json')
    if backend != 'local':
        raise ValueError('未知的视觉识别后端')
    from .tracking import CameraTracker
    return CameraTracker(settings)
