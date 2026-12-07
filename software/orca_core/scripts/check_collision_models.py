"""Offline geometry inventory and V1000/reference comparison (no motors)."""
import json
from pathlib import Path
import sys
import time
import xml.etree.ElementTree as ET

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from orca_core.vision.collision import FingerCollisionModel, stl_vertices


def main():
    package = ROOT / '.cache/upstream/orcahand_description'
    urdf = package / 'v2/models/urdf/orcahand_right.urdf'
    robot = ET.parse(urdf).getroot()
    meshes = [package / m.get('filename').removeprefix('package://orcahand_description/')
              for m in robot.findall('.//collision/geometry/mesh')]
    missing = [str(p) for p in meshes if not p.is_file()]
    if missing:
        raise RuntimeError('Missing collision meshes: ' + ', '.join(missing))
    model = FingerCollisionModel(urdf, package)
    comparisons = {}
    fingers = ROOT / '.cache/collision_reference/v1000/orca_v2/base/01_Fingers'
    for old in sorted(fingers.glob('*.stl')):
        if old.name in ('I-AP-L.stl', 'L-T-AP.stl', 'T-TP-L.stl'):
            continue
        name = old.name
        if name in ('I-IP.stl', 'M-IP.stl', 'P-IP.stl'):
            name = name.replace('.stl', '_IP.stl')
        elif name.endswith('-PP.stl'):
            name = name.replace('.stl', '_PP.stl')
        elif name == 'T-DP.stl':
            name = 'T-DP_T-DP.stl'
        new = package / 'v2/models/assets/right' / name
        before, after = stl_vertices(old), stl_vertices(new)
        a, b = np.array([before.min(0), before.max(0)]), np.array([after.min(0), after.max(0)])
        comparisons[old.name] = dict(reference_mesh=name, v1000_bounds_mm=a.tolist(),
                                    reference_bounds_mm=b.tolist(), largest_bound_difference_mm=float(np.abs(a - b).max()))
    pose = dict.fromkeys(model.required, 0.)
    start = time.perf_counter()
    result = model.check(pose, .001)
    elapsed = time.perf_counter() - start
    crossing = dict(pose, index_abd=-25., middle_abd=27.)
    crossed = model.check(crossing, .001)
    report = dict(collision_meshes=len(meshes), missing=missing, finger_joints=len(model.required),
                  model_sha256=model.digest, hardware_match_verified=False,
                  explanation='Bounds comparison alone cannot verify joint-axis locations, skin or printed assembly. V1000 safe encoder endpoints contain no measured angles.',
                  neutral=dict(safe=result.safe, pair=result.pair, conservative_gap_m=result.gap_m, check_seconds=elapsed),
                  crossing=dict(safe=crossed.safe, pair=crossed.pair, conservative_gap_m=crossed.gap_m),
                  part_comparisons=comparisons)
    path = ROOT / '.cache/collision_reference/check_report.json'
    path.write_text(json.dumps(report, indent=2) + '\n', encoding='utf-8')
    print(json.dumps({k: v for k, v in report.items() if k != 'part_comparisons'}, indent=2))
    print(f'Compared {len(comparisons)} right-hand finger parts; report: {path}')


if __name__ == '__main__':
    main()
