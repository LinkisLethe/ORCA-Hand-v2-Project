"""Display encoder feedback or slider input on the right-hand model."""
import json
import logging
import math
from pathlib import Path
import threading
from types import SimpleNamespace
from xml.etree import ElementTree as ET

import numpy as np

from .commissioning import limit_store_path
from .hand_config import OrcaHandConfig
from .joint_jog import JOINT_GROUPS, JOINT_LABELS
from .legacy_control import LegacyLimits
from .manual_limits import direction_path
from .utils.record_labels import joint_label
from .utils.ui_language import tr
from .vision.collision_guard import MeasuredMapping
from .vision.legacy_follow import EndpointMapping, mapping_path


def read_joint_maps(hand, settings_path, ranges):
    limits = LegacyLimits(hand, settings_path)
    samples_path = limit_store_path(hand).with_name('vision_angle_samples.json')
    overrides_path = mapping_path(settings_path)
    samples = json.loads(samples_path.read_text(encoding='utf-8'))['joints'] if samples_path.is_file() else {}
    overrides = json.loads(overrides_path.read_text(encoding='utf-8')) if overrides_path.is_file() else {}
    measured, estimated = {}, {}
    for joint, (low, high) in ranges.items():
        motor = hand.config.joint_to_motor_map.get(joint)
        if motor is None or not limits.ready(motor):
            continue
        start, span = limits.arc_for(motor, limits.directions)
        labels = limits.endpoints[motor]
        positive = limits.directions[motor]
        rows = samples.get(joint, [])
        signature = dict(motor=motor, endpoints=labels, positive_direction=positive)
        if rows and all(row.get('calibration') == signature for row in rows):
            try:
                measured[joint] = MeasuredMapping(motor, start, span, rows)
            except (ValueError, KeyError):
                pass
        direction = overrides.get(joint, {}).get('direction_at_max')
        if direction is None and joint.endswith(('_mcp', '_pip', '_dip', '_cmc')):
            direction = 'Inward' if set(labels) == {'Inward', 'Outward'} else None
        if direction in labels:
            estimated[joint] = EndpointMapping(motor, start, span, low, high, direction == positive, margin=0)
    return measured, estimated


def feedback_angles(client, measured, estimated, stop):
    angles, using_endpoints = {}, set()
    for joint, mapping in (estimated | measured).items():
        if stop.is_set():
            break
        counts = client.try_read_position_counts(mapping.motor)
        if counts is None:
            continue
        angle, used_endpoints = preview_angle(counts, measured.get(joint), estimated.get(joint))
        if angle is not None:
            angles[joint] = angle
        if used_endpoints:
            using_endpoints.add(joint)
    return angles, using_endpoints


def preview_angle(counts, measured, estimated):
    if measured is not None:
        try:
            return measured.angle(counts), False
        except ValueError:
            pass
    if estimated is not None:
        return estimated.angle(counts), True
    return None, False


def load_right_urdf(settings_path):
    from yourdfpy import URDF

    root = Path(settings_path).parent
    config = json.loads((root / 'upstream_teleop.json').read_text(encoding='utf-8'))
    model_path = root / config['models']['Right']['urdf']
    package = model_path.parents[3]

    def mesh_file(fname):
        return str(package / fname.removeprefix('package://orcahand_description/'))

    xml = ET.parse(model_path)
    missing = [mesh_file(mesh.attrib['filename']) for mesh in xml.findall('.//visual/geometry/mesh')
               if not Path(mesh_file(mesh.attrib['filename'])).is_file()]
    if missing:
        raise FileNotFoundError(f'Missing 3D mesh file: {missing[0]}; run scripts/setup_live_view.py')
    return URDF.load(str(model_path), filename_handler=mesh_file, load_collision_meshes=False)


def camera_model_angles(targets, ranges):
    return [min(high, max(low, targets.get(joint, 0))) for joint, (low, high) in ranges.items()]


class HandModelView:
    """Host the shared browser model in one worker."""

    def __init__(self, settings_path, title, initial_status):
        self.settings_path = Path(settings_path)
        self._title, self._initial_status = title, initial_status
        self.url = None
        self.error = None
        self._stop = threading.Event()
        self._thread = threading.Thread(target=self._run, name='orca-hand-view', daemon=True)
        self._thread.start()

    def close(self):
        self._stop.set()

    def _run(self):
        server = None
        try:
            import viser
            from viser.extras import ViserUrdf
            model = load_right_urdf(self.settings_path)
            if self._stop.is_set():
                return
            server = viser.ViserServer(host='127.0.0.1', port=8098, label=self._title)
            server.gui.configure_theme(control_width='medium', show_share_button=False)
            view = ViserUrdf(server, model, root_node_name='/hand')
            ranges = {
                joint.removeprefix('right_'): (math.degrees(low), math.degrees(high))
                for joint, (low, high) in view.get_actuated_joint_limits().items()
            }
            server.scene.set_up_direction('+y')
            server.initial_camera.position = (0.08, 0.14, -0.46)
            server.initial_camera.look_at = (0.0, 0.11, -0.015)
            status = server.gui.add_markdown(self._initial_status)
            self.url = f'http://127.0.0.1:{server.get_port()}'
            self._follow(server, view, status, ranges)
        except ImportError as exc:
            self.error = f'3D display dependencies are missing or failed to load: {exc}. Install the live-view dependencies in the control desk environment.'
            logging.getLogger(__name__).exception('3D dependencies failed to load')
        except FileNotFoundError as exc:
            self.error = f'Missing 3D model file: {exc}'
            logging.getLogger(__name__).exception('3D model files missing')
        except Exception as exc:
            self.error = str(exc)
            logging.getLogger(__name__).exception('3D view failed')
        finally:
            if server is not None:
                server.stop()


class LiveHandView(HandModelView):
    """Use the existing bus to display encoder feedback."""

    def __init__(self, hand, settings_path):
        self.hand = hand
        super().__init__(settings_path, 'ORCA Live 3D', 'Waiting for motor feedback.')

    def _follow(self, server, view, status, ranges):
        joints = tuple(ranges)
        hand = self.hand
        records = (limit_store_path(hand), direction_path(hand), mapping_path(self.settings_path),
                   limit_store_path(hand).with_name('vision_angle_samples.json'))
        previous = None
        pose = {}
        while not self._stop.wait(0.25) and hand.is_connected():
            if not server.get_clients():
                continue
            stamp = tuple(path.stat().st_mtime_ns if path.is_file() else None for path in records)
            if stamp != previous:
                measured, estimated = read_joint_maps(hand, self.settings_path, ranges)
                pose.clear()
                previous = stamp
            fresh, using_endpoints = feedback_angles(hand.motor_client, measured, estimated, self._stop)
            pose.update(fresh)
            view.update_cfg(np.radians([pose.get(joint, 0) for joint in joints]))
            pending = [joint_label(joint) for joint in joints if joint not in measured and joint not in estimated]
            missing = len(measured.keys() | estimated.keys()) - len(fresh)
            status.content = (
                f'**Pose estimated from motor feedback** / Updated {len(fresh)} / {len(joints)} joints\n\n'
                f'Of these, {len(using_endpoints)} are estimated from travel endpoints.'
                + (f' {missing} mapped joints have no new angle readings.' if missing else '')
                + ('\n\nAngle mappings need confirmation; joints remain at model zero: ' + ', '.join(pending) if pending else '')
            )


class JointSliderView(HandModelView):
    """Use saved records and browser sliders to pose the model offline."""

    def __init__(self, config_path, settings_path):
        self.config_path = config_path
        super().__init__(settings_path, 'ORCA Joint Sliders', 'Drag the sliders to control the model.')

    def _follow(self, server, view, status, ranges):
        config = OrcaHandConfig.from_config_path(str(self.config_path))
        measured, estimated = read_joint_maps(SimpleNamespace(config=config), self.settings_path, ranges)
        status.content = (f'**{len(measured.keys() | estimated.keys())} joints previewed with local calibration.** '
                          'Other joints use the official angle ranges.')
        pose = dict.fromkeys(ranges, 0.0)
        lock = threading.Lock()

        def add_slider(joint, name):
            model_low, model_high = ranges[joint]
            mapping = estimated.get(joint) or measured.get(joint)
            if mapping is None:
                low, high, step = round(model_low, 3), round(model_high, 3), 0.1
                initial = min(high, max(low, 0.0))
                source = 'Official range'
            else:
                if joint in estimated:
                    low, high = 0, mapping.span
                else:
                    low, high = map(int, (mapping.counts[0], mapping.counts[-1]))
                step = 1
                initial = min(high, max(low, round(mapping.offset(0.0))))
                source = 'Local calibration'

            def apply(value):
                value = min(high, max(low, value))
                if mapping is None:
                    pose[joint] = value
                    return f'**{tr(JOINT_LABELS[joint])}** · {value:.1f} degrees (official range)'
                counts = (mapping.start + int(value)) % 4096
                angle, used_endpoints = preview_angle(counts, measured.get(joint), estimated.get(joint))
                pose[joint] = angle
                method = 'Endpoint estimate' if used_endpoints else 'Sample interpolation'
                return (f'**{tr(JOINT_LABELS[joint])}** / Motor {mapping.motor} / Encoder {counts} · '
                        f'{angle:.1f}°({method})')

            slider = server.gui.add_slider(f'{tr(name)}({source})', low, high, step, initial)
            apply(initial)

            @slider.on_update
            def update(event):
                with lock, server.atomic():
                    status.content = apply(event.target.value)
                    view.update_cfg(np.radians(tuple(pose.values())))

        with lock:
            for finger, joints in reversed(JOINT_GROUPS):
                with server.gui.add_folder(tr(finger), expand_by_default=finger == 'Index'):
                    for joint, name in joints:
                        if joint in ranges:
                            add_slider(joint, name)
            view.update_cfg(np.radians(tuple(pose.values())))
        self._stop.wait()
