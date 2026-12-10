"""Conservative inter-finger checking, with no hardware or optional dependencies.

Each official collision mesh is enclosed by a box in its link frame. The SAT
separation is a lower bound, not an exact surface distance. False positives are
intentional. This checks different fingers, not palm, objects or the N-B base.
"""
from dataclasses import dataclass
import hashlib
import json
import math
from pathlib import Path
import struct
import xml.etree.ElementTree as ET

import numpy as np

FINGERS = ('thumb', 'index', 'middle', 'ring', 'pinky')


def stl_vertices(path):
    data = Path(path).read_bytes()
    if len(data) < 84:
        raise ValueError(f'Invalid binary STL: {path}')
    count = struct.unpack_from('<I', data, 80)[0]
    if not count or len(data) != 84 + count * 50:
        raise ValueError(f'Invalid binary STL size: {path}')
    dtype = np.dtype([('normal', '<f4', (3,)), ('vertices', '<f4', (3, 3)), ('attribute', '<u2')])
    vertices = np.frombuffer(data, dtype=dtype, offset=84)['vertices'].reshape(-1, 3).astype(float)
    if not np.isfinite(vertices).all():
        raise ValueError('Non-finite mesh')
    return vertices


def rotation(axis, angle):
    axis = np.asarray(axis, dtype=float)
    axis = axis / np.linalg.norm(axis)
    x, y, z = axis
    cross = np.array([[0, -z, y], [z, 0, -x], [-y, x, 0]])
    return np.eye(3) + math.sin(angle) * cross + (1 - math.cos(angle)) * (cross @ cross)


def origin(element):
    out = np.eye(4)
    if element is not None:
        out[:3, 3] = np.fromstring(element.get('xyz', '0 0 0'), sep=' ')
        r, p, y = np.fromstring(element.get('rpy', '0 0 0'), sep=' ')
        out[:3, :3] = rotation([0, 0, 1], y) @ rotation([0, 1, 0], p) @ rotation([1, 0, 0], r)
    return out


def box_gap(a, b):
    """Maximum separating-axis gap; <= 0 means overlapping boxes."""
    ca, ra, ha = a
    cb, rb, hb = b
    axes = np.concatenate((ra.T, rb.T, np.cross(ra.T[:, None, :], rb.T[None, :, :]).reshape(-1, 3)))
    lengths = np.linalg.norm(axes, axis=1)
    axes = axes[lengths > 1e-10] / lengths[lengths > 1e-10, None]
    gaps = np.abs(axes @ (cb - ca)) - np.abs(axes @ ra) @ ha - np.abs(axes @ rb) @ hb
    return float(gaps.max())


@dataclass(frozen=True)
class Check:
    safe: bool
    pair: tuple = ()
    gap_m: float = math.inf


class FingerCollisionModel:
    def __init__(self, urdf, package_root):
        self.urdf = Path(urdf).resolve()
        self.package_root = Path(package_root).resolve()
        robot = ET.parse(self.urdf).getroot()
        self.joints = []
        self.required = set()
        self.angle_ranges = {}
        self.boxes = {}
        self.files = {self.urdf}
        for joint in robot.findall('joint'):
            name = joint.get('name').removeprefix('right_')
            if not any(name.startswith(f + '_') for f in FINGERS):
                continue
            moving = joint.get('type') == 'revolute'
            if moving:
                self.required.add(name)
                limit = joint.find('limit')
                if limit is not None:
                    self.angle_ranges[name] = tuple(math.degrees(float(limit.get(k))) for k in ('lower', 'upper'))
            elif joint.get('type') != 'fixed':
                raise ValueError('Unsupported finger joint')
            axis = np.fromstring(joint.find('axis').get('xyz'), sep=' ') if moving else None
            self.joints.append((name, joint.find('parent').get('link'), joint.find('child').get('link'),
                                origin(joint.find('origin')), axis))
        for link in robot.findall('link'):
            name = link.get('name')
            if not any(name.startswith('right_' + f + '_') for f in FINGERS):
                continue
            pieces = []
            for shape in link.findall('collision'):
                mesh = shape.find('geometry/mesh')
                if mesh is None:
                    raise ValueError('Expected mesh collision geometry')
                relative = mesh.get('filename').removeprefix('package://orcahand_description/')
                path = (self.package_root / relative).resolve()
                if not path.is_relative_to(self.package_root):
                    raise ValueError('Mesh outside model package')
                self.files.add(path)
                vertices = stl_vertices(path) * np.fromstring(mesh.get('scale', '1 1 1'), sep=' ')
                t = origin(shape.find('origin'))
                vertices = vertices @ t[:3, :3].T + t[:3, 3]
                lo, hi = vertices.min(0), vertices.max(0)
                pieces.append(((lo + hi) / 2, (hi - lo) / 2))
            if pieces:
                self.boxes[name] = pieces
        if len(self.required) != 16 or len(self.boxes) != 16:
            raise ValueError('Expected complete right-hand 16-joint collision model')
        # Upper bounds on distance from each ancestor joint axis to a mesh point.
        chains = {'right_carpals': {}}
        pending = list(self.joints)
        while pending:
            remaining = []
            for name, parent, child, fixed, axis in pending:
                if parent not in chains:
                    remaining.append((name, parent, child, fixed, axis))
                    continue
                chains[child] = {j: d + np.linalg.norm(fixed[:3, 3]) for j, d in chains[parent].items()}
                if axis is not None:
                    chains[child][name] = 0.0
            if len(remaining) == len(pending):
                raise ValueError('Disconnected finger model')
            pending = remaining
        self.reaches = {link: {j: distance + max(np.linalg.norm(c) + np.linalg.norm(h) for c, h in pieces)
                               for j, distance in chains[link].items()} for link, pieces in self.boxes.items()}
        self.digest = hashlib.sha256(b''.join(p.read_bytes() for p in sorted(self.files))).hexdigest()

    def world_boxes(self, angles):
        if set(angles) != self.required or not all(math.isfinite(v) for v in angles.values()):
            raise ValueError('Collision check needs all 16 measured finger angles, including idle joints')
        if any(not low - 1e-6 <= angles[j] <= high + 1e-6 for j, (low, high) in self.angle_ranges.items()):
            raise ValueError('Measured finger angle outside model range; verify joint coordinates')
        transforms = {'right_carpals': np.eye(4)}
        pending = list(self.joints)
        while pending:
            remaining = []
            for name, parent, child, fixed, axis in pending:
                if parent not in transforms:
                    remaining.append((name, parent, child, fixed, axis))
                    continue
                motion = np.eye(4)
                if axis is not None:
                    motion[:3, :3] = rotation(axis, math.radians(angles[name]))
                transforms[child] = transforms[parent] @ fixed @ motion
            if len(remaining) == len(pending):
                raise ValueError('Disconnected finger kinematics')
            pending = remaining
        result = []
        for link, pieces in self.boxes.items():
            t = transforms[link]
            for center, half in pieces:
                result.append((link, (t[:3, :3] @ center + t[:3, 3], t[:3, :3], half)))
        return result

    def check(self, angles, clearance_m, inflation_m=0.0):
        padding = inflation_m if isinstance(inflation_m, dict) else dict.fromkeys(self.boxes, inflation_m)
        if not math.isfinite(clearance_m) or clearance_m < 0 or any(not math.isfinite(v) or v < 0 for v in padding.values()):
            raise ValueError('Invalid collision clearance')
        boxes = self.world_boxes(angles)
        closest = Check(True)
        for i, (name_a, a) in enumerate(boxes):
            for name_b, b in boxes[i + 1:]:
                if name_a.split('_')[1] == name_b.split('_')[1]:
                    continue
                gap = box_gap(a, b) - padding[name_a] - padding[name_b]
                if gap < closest.gap_m:
                    closest = Check(gap > clearance_m, (name_a, name_b), gap)
        return closest

    def check_path(self, start, end, clearance_m, step_deg=0.5):
        """Check synchronized interpolation plus a conservative sweep allowance.

        Reach is derived from ancestor joint translations and mesh radii,
        overbounding each shape's distance from its joint axes.
        The allowance covers the intervals between samples, not only endpoints.
        """
        self.world_boxes(start)
        self.world_boxes(end)
        if not math.isfinite(step_deg) or step_deg <= 0:
            raise ValueError('Invalid path resolution')
        delta = {j: end[j] - start[j] for j in self.required}
        steps = max(1, math.ceil(max(map(abs, delta.values())) / step_deg))
        if steps > 1000:
            raise ValueError('Collision path too long')
        inflation = self.motion_padding({j: abs(d) / (2 * steps) for j, d in delta.items()})
        for i in range(steps + 1):
            pose = {j: start[j] + delta[j] * i / steps for j in self.required}
            result = self.check(pose, clearance_m, inflation)
            if not result.safe:
                return result
        return result

    def check_reachable(self, start, bounds_deg, clearance_m):
        """Cover asynchronous joint motion in a box of possible angle changes."""
        if set(bounds_deg) != self.required or any(not math.isfinite(v) or v < 0 for v in bounds_deg.values()):
            raise ValueError('Invalid motion bounds')
        return self.check(start, clearance_m, self.motion_padding(bounds_deg))

    def motion_padding(self, bounds_deg):
        return {link: sum(radius * math.radians(bounds_deg[j]) for j, radius in reaches.items())
                for link, reaches in self.reaches.items()}


def config_path(settings_path):
    return Path(settings_path).with_name('vision_collision.json')


def readiness(settings_path):
    path = config_path(settings_path)
    if not path.exists():
        return None  # Legacy/test configurations explicitly have no guard.
    config = json.loads(path.read_text(encoding='utf-8'))
    if config.get('enabled') is not True:
        return None
    if config.get('hardware_match_verified') is not True:
        raise ValueError('Collision protection is unverified: V1000 model alignment with the physical hand is unknown. Following is disabled.')
    if not config.get('joint_samples'):
        raise ValueError('Collision protection lacks measured angles: safe travel endpoints cannot serve as model angle endpoints. Following is disabled.')
    return config
