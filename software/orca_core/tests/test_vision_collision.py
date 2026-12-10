"""Collision geometry and command gating; synthetic meshes and serial only."""
import json
import math
import struct
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock

import numpy as np
import pytest

from orca_core.vision.collision import FingerCollisionModel, Check, box_gap, readiness, rotation
from orca_core.vision.collision_guard import MeasuredMapping, CollisionGuard
from orca_core.vision.upstream import FINGER_JOINTS
from orca_core.utils.timing import monotonic


def write_cube(path, center=(0, 0, 0), half=0.01):
    vertices = np.array([[x, y, z] for x in (-half, half) for y in (-half, half) for z in (-half, half)]) + center
    faces = [(0, 1, 3), (0, 3, 2), (4, 6, 7), (4, 7, 5), (0, 4, 5), (0, 5, 1),
             (2, 3, 7), (2, 7, 6), (0, 2, 6), (0, 6, 4), (1, 5, 7), (1, 7, 3)]
    data = b'\0' * 80 + struct.pack('<I', len(faces))
    for face in faces:
        data += struct.pack('<12fH', 0, 0, 0, *vertices[list(face)].ravel(), 0)
    path.write_bytes(data)


@pytest.fixture
def model(tmp_path):
    write_cube(tmp_path / 'cube.stl')
    write_cube(tmp_path / 'arm.stl', (0.05, 0, 0))
    xml = ['<robot name="test"><link name="right_carpals"/>']
    for i, joint in enumerate(sorted(FINGER_JOINTS)):
        link = 'right_' + joint
        mesh, xyz = ('arm.stl', '0 0 0') if joint == 'thumb_abd' else ('cube.stl', '0.05 0 0') if joint == 'index_abd' else ('cube.stl', f'{i + 1} 0 0')
        xml.append(f'<link name="{link}"><collision><geometry><mesh filename="{mesh}"/></geometry></collision></link>')
        xml.append(f'<joint name="{link}" type="revolute"><parent link="right_carpals"/><child link="{link}"/>'
                   f'<origin xyz="{xyz}"/><axis xyz="0 0 1"/></joint>')
    xml.append('</robot>')
    path = tmp_path / 'test.urdf'
    path.write_text(''.join(xml))
    return FingerCollisionModel(path, tmp_path)


def test_box_separation_and_rotation():
    a = (np.zeros(3), np.eye(3), np.ones(3))
    b = (np.array([3., 0, 0]), np.eye(3), np.ones(3))
    assert box_gap(a, b) == pytest.approx(1)
    b = (np.array([2., 0, 0]), rotation([0, 0, 1], math.pi / 4), np.ones(3))
    assert box_gap(a, b) < 0


def test_sweep_rejects_collision_between_safe_endpoints(model):
    start = dict.fromkeys(model.required, 0.)
    end = dict(start)
    start['thumb_abd'], end['thumb_abd'] = -90, 90
    assert model.check(start, .001).safe
    assert model.check(end, .001).safe
    assert not model.check_path(start, end, .001).safe
    assert not model.check_reachable(start, {j: 180 if j == 'thumb_abd' else 0 for j in start}, .001).safe
    assert model.check_path(start, start, .001).safe


def test_all_finger_feedback_required_and_geometry_missing_fails(model):
    with pytest.raises(ValueError, match='all 16'):
        model.check({'thumb_abd': 0}, .001)
    (model.package_root / 'cube.stl').unlink()
    with pytest.raises(FileNotFoundError):
        FingerCollisionModel(model.urdf, model.package_root)


def test_samples_reuse_wrapped_safe_arc_without_assuming_rom():
    # Safe endpoints at 3500 and 404 correspond to measured 20 and 70 degrees,
    # not the model's full ROM. Midpoint encoder is 3950.
    mapping = MeasuredMapping(2, 3500, 1000, [dict(position_counts=3500, angle_deg=20),
                                             dict(position_counts=404, angle_deg=70)])
    assert mapping.angle(3950) == pytest.approx(42.5)
    assert mapping.offset(42.5) == pytest.approx(450)
    assert mapping.offset(-100) == 20
    assert mapping.offset(200) == 980
    with pytest.raises(ValueError, match='outside'):
        mapping.angle(3499)
    reverse = MeasuredMapping(2, 3500, 1000, [dict(position_counts=3500, angle_deg=70),
                                             dict(position_counts=404, angle_deg=20)])
    assert reverse.offset(70) == 20


def test_no_extrapolation_and_invalid_calibration():
    mapping = MeasuredMapping(2, 0, 1000, [dict(position_counts=100, angle_deg=0), dict(position_counts=900, angle_deg=80)])
    with pytest.raises(ValueError, match='coverage'):
        mapping.angle(50)
    with pytest.raises(ValueError, match='monotonic'):
        MeasuredMapping(2, 0, 1000, [dict(position_counts=100, angle_deg=0), dict(position_counts=900, angle_deg=0)])


def test_unverified_model_and_missing_angles_are_explicit(tmp_path):
    path = tmp_path / 'vision_collision.json'
    path.write_text(json.dumps(dict(enabled=True, hardware_match_verified=False)))
    with pytest.raises(ValueError, match='V1000'):
        readiness(tmp_path / 'vision_teleop.json')
    path.write_text(json.dumps(dict(enabled=True, hardware_match_verified=True)))
    with pytest.raises(ValueError, match='measured angles'):
        readiness(tmp_path / 'vision_teleop.json')


def test_guard_uses_actual_angles_including_idle_joints_and_holds_when_close(model):
    guard = CollisionGuard.__new__(CollisionGuard)
    guard.model, guard.clearance, guard.lease, guard.horizon, guard.speed_bound = model, .001, 1., .1, 30.
    guard.last_read = monotonic()
    guard.maps = {j: SimpleNamespace(max_deg_per_count=.1) for j in model.required}
    pose = dict.fromkeys(model.required, 0.)
    pose['thumb_abd'] = -90
    assert guard.decide(pose, {'thumb_abd': -89}) == 30
    # Index is not among commanded joints, but must still block thumb movement.
    pose['thumb_abd'] = 0
    assert guard.decide(pose, {'thumb_abd': 1}) == 0
    assert 'Collision hold' in guard.message
    guard.last_read -= 2
    with pytest.raises(ValueError, match='expired'):
        guard.decide(pose, {})
