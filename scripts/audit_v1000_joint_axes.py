"""Compare URDF joint axis lines with exact cylindrical surfaces in V1000 STEP.

This checks CAD axes only, not print tolerances, skin or encoder calibration.
No CAD code is executed; the limited STEP reader resolves analytic entities.
"""
import json
import copy
from pathlib import Path
import re
import sys
import xml.etree.ElementTree as ET
import zipfile

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from orca_core.vision.collision import FingerCollisionModel, origin, stl_vertices

PARTS = {'right_carpals': 'Carpals_R-Carpals_selection.step',
         'right_thumb_tp': 'T-TP-R.step', 'right_thumb_ap': 'R-T-AP_selection_T-AP.step',
         'right_thumb_pp': 'PP_T-PP_PP.step', 'right_thumb_dp': 'T-DP_JointSensing_T-DP_T-DP.step'}
for finger, letter in [('index', 'I'), ('middle', 'M'), ('ring', 'M'), ('pinky', 'P')]:
    PARTS[f'right_{finger}_ap'] = 'I-AP-R_selection_AP.step' if finger == 'index' else f'{letter}-AP_selection_AP.step'
    PARTS[f'right_{finger}_pp'] = 'PP_M-PP_selection.step' if letter == 'M' else f'PP_{letter}-PP_PP.step'
    PARTS[f'right_{finger}_dp'] = f'IP_{letter}-IP_IP.step'


def cylinders(path):
    text = Path(path).read_text(encoding='utf-8')
    if 'SI_UNIT(.MILLI.,.METRE.)' not in text:
        raise ValueError('Expected millimetre STEP units')
    entities = {key: value for key, value in re.findall(r'#(\d+)\s*=\s*(.*?);', text, re.S)}
    def vector(key, kind):
        value = entities[key]
        if not value.startswith(kind + '('):
            raise ValueError('Unexpected STEP vector type')
        match = re.search(r'\(([^()]*)\)\s*\)$', value)
        v = np.array([float(n) for n in match[1].split(',')])
        if v.shape != (3,) or not np.isfinite(v).all():
            raise ValueError('Invalid STEP vector')
        return v
    result = []
    for key, value in entities.items():
        if not value.startswith('CYLINDRICAL_SURFACE('):
            continue
        placement = entities[re.findall(r'#(\d+)', value)[0]]
        if not placement.startswith('AXIS2_PLACEMENT_3D('):
            raise ValueError('Expected analytic placement')
        refs = re.findall(r'#(\d+)', placement)
        point = vector(refs[0], 'CARTESIAN_POINT')
        axis = vector(refs[1], 'DIRECTION')
        axis /= np.linalg.norm(axis)
        radius = float(value.rsplit(',', 1)[1].rstrip(')'))
        result.append((key, point, axis, radius))
    return result


def compare_axis(path, point, axis):
    matches = []
    axis = axis / np.linalg.norm(axis)
    for key, center, direction, radius in cylinders(path):
        angle = np.degrees(np.arccos(np.clip(abs(axis @ direction), -1, 1)))
        if angle < .01:
            distance = float(np.linalg.norm(np.cross(center - point, axis)))
            matches.append(dict(entity=key, distance_mm=distance, axis_angle_deg=float(angle),
                                radius_mm=radius, center_mm=center.tolist(), axis=direction.tolist()))
    matches.sort(key=lambda item: item['distance_mm'])
    return matches[:4]


def audit_print_geometry():
    """Inspect normal solid parts only; slicer modifier cubes are not printed."""
    path = ROOT / '.cache/collision_reference/ORCA_v1000_NB_Right_P1S.3mf'
    source = ROOT / '.cache/collision_reference/v1000/orca_v2/base/01_Fingers'
    ns = {'m': 'http://schemas.microsoft.com/3dmanufacturing/core/2015/02'}
    rows = []
    with zipfile.ZipFile(path) as archive:
        config = ET.fromstring(archive.read('Metadata/model_settings.config'))
        model = ET.fromstring(archive.read('3D/3dmodel.model'))
        if model.get('unit') != 'millimeter':
            raise ValueError('Expected millimetre print units')
        objects = {e.get('id'): e for e in model.findall('m:resources/m:object', ns)}
        builds = {e.get('objectid'): e for e in model.findall('m:build/m:item', ns)}
        for obj in config.findall('object'):
            name = next((m.get('value') for m in obj.findall('metadata') if m.get('key') == 'name'), '')
            if not (source / name).is_file():
                continue
            normal_ids = {p.get('id') for p in obj.findall('part') if p.get('subtype') == 'normal_part'}
            for component in objects[obj.get('id')].findall('m:components/m:component', ns):
                if component.get('objectid') not in normal_ids:
                    continue
                subpath = next(v for k, v in component.attrib.items() if k.endswith('}path'))
                sub = ET.fromstring(archive.read(subpath.lstrip('/')))
                mesh = next(e for e in sub.findall('m:resources/m:object', ns) if e.get('id') == component.get('objectid'))
                a = np.array([[float(v.get(k)) for k in ('x', 'y', 'z')] for v in mesh.findall('m:mesh/m:vertices/m:vertex', ns)])
                b = stl_vertices(source / name)
                def normalized(vertices):
                    centered = vertices - (vertices.min(0) + vertices.max(0)) / 2
                    return set(map(tuple, np.round(centered, 3)))
                va, vb = normalized(a), normalized(b)
                overlap = len(va & vb) / max(len(va), len(vb))
                transforms = [component.get('transform'), builds[obj.get('id')].get('transform')]
                rigid = True
                for text in transforms:
                    if text:
                        matrix = np.fromstring(text, sep=' ').reshape(4, 3)[:3]
                        rigid &= bool(np.allclose(matrix.T @ matrix, np.eye(3), atol=1e-6) and np.linalg.det(matrix) > 0)
                rows.append(dict(object_id=obj.get('id'), part=name, rigid_print_transforms=rigid,
                                 normalized_vertex_overlap_at_0_001mm=overlap,
                                 max_extent_difference_mm=float(np.max(np.abs(np.ptp(a, axis=0) - np.ptp(b, axis=0))))))
    return rows


def build_v1000_model(urdf):
    """Retain reference skin pieces and add bounds around actual V1000 solids.

    This uses the audited common local axis coordinates; no runtime mesh source
    is modified. The resulting geometry remains conservative and approximate.
    """
    tree = ET.parse(urdf)
    robot = tree.getroot()
    reference = FingerCollisionModel(urdf, urdf.parents[3])
    coverage = {}
    for link in robot.findall('link'):
        name = link.get('name')
        if name not in reference.boxes:
            continue
        visual = link.find('visual')
        file = Path(visual.find('geometry/mesh').get('filename')).name
        file = file.replace('_PP.stl', '.stl').replace('_IP.stl', '.stl').replace('T-DP_T-DP.stl', 'T-DP.stl')
        relative = 'collision_reference/v1000/orca_v2/base/01_Fingers/' + file
        vertices = stl_vertices(ROOT / '.cache' / relative) * .001
        t = origin(visual.find('origin'))
        points = vertices @ t[:3, :3].T + t[:3, 3]
        gap = np.stack([np.max(np.abs(points - c) - h, axis=1) for c, h in reference.boxes[name]], axis=1).min(1)
        coverage[name] = dict(reference_box_undercoverage_mm=max(0., float(gap.max() * 1000)),
                              added_solid=file)
        collision = ET.SubElement(link, 'collision', {'name': name + '_v1000_solid'})
        if visual.find('origin') is not None:
            collision.append(copy.deepcopy(visual.find('origin')))
        geometry = ET.SubElement(collision, 'geometry')
        ET.SubElement(geometry, 'mesh', {'filename': 'package://orcahand_description/' + relative, 'scale': '.001 .001 .001'})
    for mesh in robot.findall('.//mesh'):
        prefix = 'package://orcahand_description/v2/'
        if mesh.get('filename').startswith(prefix):
            mesh.set('filename', mesh.get('filename').replace(prefix, 'package://orcahand_description/upstream/orcahand_description/v2/', 1))
    destination = ROOT / '.cache/collision_reference/v1000_collision.urdf'
    tree.write(destination, encoding='utf-8', xml_declaration=True)
    derived = FingerCollisionModel(destination, ROOT / '.cache')
    for link in robot.findall('link'):
        name = link.get('name')
        if name not in coverage:
            continue
        shape = link.findall('collision')[-1]
        mesh = shape.find('geometry/mesh')
        points = stl_vertices(ROOT / '.cache' / mesh.get('filename').removeprefix('package://orcahand_description/')) * .001
        t = origin(shape.find('origin'))
        points = points @ t[:3, :3].T + t[:3, 3]
        c, h = derived.boxes[name][-1]
        # A convex box containing every vertex contains every STL triangle too.
        if not np.all(np.abs(points - c) <= h + 1e-12):
            raise ValueError('V1000 solid coverage failed')
        coverage[name]['v1000_solid_fully_bounded'] = True
    return dict(urdf=str(destination), package_root=str(ROOT / '.cache'), model_sha256=derived.digest,
                coverage=coverage, reference_skin_not_physically_verified=True)


def main():
    base = ROOT / '.cache/collision_reference/v1000/orca_v2/base/STEP Files/Hand'
    urdf = ROOT / '.cache/upstream/orcahand_description/v2/models/urdf/orcahand_right.urdf'
    robot = ET.parse(urdf).getroot()
    links = {e.get('name'): e for e in robot.findall('link')}
    results = {}
    for joint in robot.findall('joint'):
        if joint.get('type') != 'revolute' or joint.get('name') == 'right_wrist':
            continue
        parent, child = joint.find('parent').get('link'), joint.find('child').get('link')
        axis = np.fromstring(joint.find('axis').get('xyz'), sep=' ')
        t = origin(joint.find('origin'))
        record = {}
        for side, link, point, direction in [('child', child, np.zeros(3), axis),
                                             ('parent', parent, t[:3, 3], t[:3, :3] @ axis)]:
            visual = origin(links[link].find('visual/origin'))
            local_point = (visual[:3, :3].T @ (point - visual[:3, 3])) * 1000
            local_axis = visual[:3, :3].T @ direction
            matches = compare_axis(base / PARTS[link], local_point, local_axis)
            record[side] = dict(part=PARTS[link], expected_point_mm=local_point.tolist(),
                                expected_axis=local_axis.tolist(), nearest_parallel_cylinders=matches,
                                matched=bool(matches and matches[0]['distance_mm'] < .05))
        results[joint.get('name')] = record
    matched = sum(r['parent']['matched'] and r['child']['matched'] for r in results.values())
    print_parts = audit_print_geometry()
    derived = build_v1000_model(urdf)
    report = dict(hardware_revision='a5743dc54612371127ba8503d928ba3a6436c2d8',
                  method='URDF axis transformed to mesh local mm; matched to analytic STEP cylinder axis on both joined parts',
                  tolerance_mm=.05, matched_joints=matched, total_joints=len(results), joints=results,
                  print_parts=print_parts,
                  derived_model=derived,
                  limitations='Analytic axis-line match alone does not prove skin coverage, assembly phase/zero angle, translation along the axis, or physical calibration.')
    dest = ROOT / '.cache/collision_reference/joint_axes_report.json'
    dest.write_text(json.dumps(report, indent=2) + '\n')
    for name, record in results.items():
        print(name, {side: round(value['nearest_parallel_cylinders'][0]['distance_mm'], 6)
                           if value['nearest_parallel_cylinders'] else None for side, value in record.items()})
    print(f'CAD axis-line matches: {matched}/{len(results)}. Report: {dest}')
    print('Print solids:', len(print_parts), 'minimum vertex overlap:', min(r['normalized_vertex_overlap_at_0_001mm'] for r in print_parts),
          'all print transforms rigid:', all(r['rigid_print_transforms'] for r in print_parts))


if __name__ == '__main__':
    main()
