"""Reproducible CPU IK benchmark; synthetic poses, no camera or motor access.

Run with the upstream interpreter and -I, like upstream_teleop_worker.py.
"""
import argparse
import json
from pathlib import Path
import time


def synthetic_hand(bend):
    import numpy as np
    points = np.zeros((21, 3))
    points[1:5] = [[-.02, .015, 0], [-.035, .0275, 0], [-.05, .04, 0], [-.065, .0525, 0]]
    for base, origin in zip((5, 9, 13, 17), ((-.02, .045, 0), (0, .05, 0), (.0175, .045, 0), (.0325, .0375, 0))):
        points[base] = origin
        for offset, length in enumerate((.0225, .016, .0125), 1):
            angle = np.radians(bend * offset)
            points[base + offset] = points[base + offset - 1] + length * np.array([0, np.cos(angle), -np.sin(angle)])
    return points


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--settings', default=str(Path(__file__).resolve().parents[1] / 'upstream_teleop.json'))
    parser.add_argument('--frames', type=int, default=120)
    parser.add_argument('--output', required=True)
    args = parser.parse_args()
    import numpy as np
    import torch
    import orca_core
    from orca_teleop.retargeting.retargeter import Retargeter, TargetPose
    settings_path = Path(args.settings).resolve()
    config = json.loads(settings_path.read_text(encoding='utf-8'))
    model = config['models']['Right']
    model_path = str(Path(orca_core.__file__).resolve().parent / model['config'])
    urdf = str(settings_path.parent / model['urdf'])
    results = []
    outputs = []
    for threads in (2, 1):
        torch.set_num_threads(threads)
        retargeter = Retargeter.from_paths(model_path, urdf, backend=config['backend'])
        for _ in range(40):
            retargeter.retarget(TargetPose(synthetic_hand(0), source='mediapipe'))
        timings, poses = [], []
        for i in range(args.frames):
            target = TargetPose(synthetic_hand(25 * (1 - np.cos(i / 12))), source='mediapipe')
            start = time.perf_counter()
            result = retargeter.retarget(target)
            timings.append((time.perf_counter() - start) * 1000)
            poses.append(list(result.as_dict().values()))
        outputs.append(np.asarray(poses))
        results.append(dict(threads=threads, frames=len(timings), median_ms=float(np.median(timings)),
                            p95_ms=float(np.percentile(timings, 95)), max_ms=max(timings)))
    report = dict(backend=config['backend'], results=results,
                  max_thread_output_difference_deg=float(np.max(np.abs(outputs[0] - outputs[1]))),
                  scope='Synthetic-pose CPU IK only; excludes camera inference, UI and motors')
    Path(args.output).write_text(json.dumps(report, indent=2), encoding='utf-8')
    print(json.dumps(report, indent=2))


if __name__ == '__main__':
    main()
