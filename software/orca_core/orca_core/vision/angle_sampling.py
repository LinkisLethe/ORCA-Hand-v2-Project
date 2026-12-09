"""Supervised single-joint encoder/estimated-angle sampling, never auto-sweep."""
import copy
from datetime import datetime, timezone
import json
import math
from pathlib import Path
import time
import uuid
import xml.etree.ElementTree as ET

from ..commissioning import limit_store_path, write_json_atomic
from ..legacy_control import LegacyLimits, bus_for
from ..legacy_motion import StepController
from ..utils.timing import monotonic
from .collision_guard import MeasuredMapping


class AngleSamplingSession:
    def __init__(self, hand, settings_path):
        if not hand.is_connected() or hand.motor_client.motor_type != 'sts3215':
            raise ValueError('Connect an STS3215 hand first')
        self.hand, self.settings_path = hand, Path(settings_path)
        self.path = limit_store_path(hand).with_name('vision_angle_samples.json')
        self.bus = bus_for(hand, 'calibrate_joint_angle')
        self.controller = None
        self.joint = None
        self.capture_sample = None
        self.signature = None
        self._timeouts = self.bus.serial.timeout, getattr(self.bus.serial, 'write_timeout', None)
        with hand.motor_client._bus_lock:
            self.bus.serial.timeout, self.bus.serial.write_timeout = .005, .2

    def _limits(self):
        limits = LegacyLimits(self.hand, self.settings_path)
        if self.joint is None:
            raise ValueError('Select one finger joint first')
        mid = self.hand.config.joint_to_motor_map[self.joint]
        limits.require_ready([mid])
        signature = dict(motor=mid, endpoints=limits.endpoints[mid], positive_direction=limits.directions[mid])
        if self.signature is not None and signature != self.signature:
            self.release()
            raise ValueError('Saved limits changed; select the joint again')
        return limits, mid, signature

    def select(self, joint):
        if joint == 'wrist' or joint not in self.hand.config.joint_to_motor_map:
            raise ValueError('Select one of the 16 finger joints; wrist excluded')
        self.release()
        self.joint, self.signature = joint, None
        limits, mid, signature = self._limits()
        self.signature = copy.deepcopy(signature)
        start, span = limits.arc_for(mid, limits.directions)
        return dict(joint=joint, motor=mid, positive_direction=limits.directions[mid],
                    negative_direction=next(d for d in limits.endpoints[mid] if d != limits.directions[mid]),
                    safe_arc_start=start, safe_arc_span=span, margin_counts=limits.MARGIN,
                    note='Selection sends no motor command. Jog is one encoder step, not a joint-angle step.')

    def jog(self, sign):
        if type(sign) is not int or sign not in (-1, 1):
            raise ValueError('Direction must be +1 or -1')
        self.capture_sample = None
        limits, mid, _ = self._limits()
        try:
            with self.hand.motor_client._bus_lock:
                self.hand.motor_client._stop_load_protection()
                if self.controller is None:
                    self.controller = StepController(self.bus, limits)
                    self.controller.directions = dict(limits.directions)
                self.controller.start([mid], sign, continuous=False, speed=30)
                started = monotonic()
                while self.controller.poll():
                    if monotonic() - started > .8:
                        raise TimeoutError('Single-joint step timed out')
                    time.sleep(.005)
                self.controller.halt()
                return dict(joint=self.joint, position_counts=self.bus.read_position(mid), stopped=True)
        except BaseException:
            self.release()
            raise

    def capture(self):
        limits, mid, signature = self._limits()
        with self.hand.motor_client._bus_lock:
            if self.controller is not None:
                self.controller.halt()
            first = self.bus.read_position(mid)
            time.sleep(.05)
            position = self.bus.read_position(mid)
        if abs((position - first + 2048) % 4096 - 2048) > 2:
            raise ValueError('Joint still moving; wait and capture again')
        limits.distance_to_limit(position, 1, limits.arc_for(mid, limits.directions))
        self.capture_sample = dict(token=uuid.uuid4().hex[:12], joint=self.joint, motor=mid,
                                   position_counts=position, calibration=copy.deepcopy(signature),
                                   timestamp_utc=datetime.now(timezone.utc).isoformat())
        return copy.deepcopy(self.capture_sample)

    def record(self, token, angle):
        if isinstance(angle, bool) or not isinstance(angle, (int, float)) or not math.isfinite(angle) or abs(angle) > 180:
            raise ValueError('Enter a finite estimated joint angle in degrees')
        sample = self.capture_sample
        if sample is None or sample['token'] != token or sample['joint'] != self.joint:
            raise ValueError('Capture expired or wrong token; capture the current pose again')
        _, mid, _ = self._limits()
        with self.hand.motor_client._bus_lock:
            current = self.bus.read_position(mid)
        if abs((current - sample['position_counts'] + 2048) % 4096 - 2048) > 2:
            self.capture_sample = None
            raise ValueError('Joint moved after capture; angle was not saved')
        data = self.read_samples()
        rows = data['joints'].setdefault(self.joint, [])
        saved = dict(sample, angle_deg=float(angle), source='user_estimate', accuracy='approximate')
        rows[:] = [row for row in rows if row['position_counts'] != sample['position_counts']]
        rows.append(saved)
        write_json_atomic(self.path, data)
        self.capture_sample = None
        return dict(joint=self.joint, saved_samples=len(rows), sample=saved)

    def read_samples(self):
        return json.loads(self.path.read_text(encoding='utf-8')) if self.path.exists() else dict(schema_version=1, joints={})

    def export(self):
        """Merge completed samples only; never assert hardware/model verification."""
        config_path = self.settings_path.with_name('vision_collision.json')
        config = json.loads(config_path.read_text(encoding='utf-8'))
        robot = ET.parse(self.settings_path.parent / config['urdf']).getroot()
        ranges = {j.get('name').removeprefix('right_'): tuple(math.degrees(float(j.find('limit').get(k))) for k in ('lower', 'upper'))
                  for j in robot.findall('joint') if j.get('type') == 'revolute' and j.get('name') != 'right_wrist'}
        limits = LegacyLimits(self.hand, self.settings_path)
        data, output, signatures = self.read_samples(), {}, {}
        for joint, rows in data['joints'].items():
            if joint not in ranges:
                raise ValueError(f'Unknown model joint: {joint}')
            if len(rows) < 2:
                continue
            mid = self.hand.config.joint_to_motor_map[joint]
            limits.require_ready([mid])
            signature = dict(motor=mid, endpoints=limits.endpoints[mid], positive_direction=limits.directions[mid])
            if any(r['calibration'] != signature for r in rows):
                raise ValueError(f'{joint}: safe limits changed since sampling')
            lo, hi = ranges[joint]
            if any(not lo - 1e-6 <= r['angle_deg'] <= hi + 1e-6 for r in rows):
                raise ValueError(f'{joint}: estimated angles outside model range {lo:.1f}..{hi:.1f}; check zero/sign')
            start, span = limits.arc_for(mid, limits.directions)
            MeasuredMapping(mid, start, span, rows)  # Reject ambiguous or flat interpolation.
            output[joint] = [dict(position_counts=r['position_counts'], angle_deg=r['angle_deg'], source='user_estimate') for r in rows]
            signatures[joint] = signature
        if not output:
            raise ValueError('No joint has two usable samples yet')
        config.setdefault('joint_samples', {}).update(output)
        config.setdefault('sample_limit_signatures', {}).update(signatures)
        config['angle_sample_source'] = 'user_estimate'
        write_json_atomic(config_path, config)
        return dict(exported_joints=sorted(output), missing_joints=sorted(set(ranges) - set(config['joint_samples'])),
                    note='Estimated angles exported; model verification flags unchanged.')

    def release(self):
        self.capture_sample = None
        if self.controller is not None:
            with self.hand.motor_client._bus_lock:
                self.controller.stop()
                for mid in self.controller.modified:
                    self.bus.verify_byte(mid, 40, 0)
            self.controller = None

    def close(self):
        try:
            self.release()
        finally:
            with self.hand.motor_client._bus_lock:
                self.bus.serial.timeout, self.bus.serial.write_timeout = self._timeouts
