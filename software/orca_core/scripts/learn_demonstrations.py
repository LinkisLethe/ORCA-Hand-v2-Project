"""Fit/evaluate existing paired demonstrations offline; optionally select for follow."""
import argparse
import hashlib
import json
from pathlib import Path
import sys
from types import SimpleNamespace

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from orca_core.commissioning import write_json_atomic
from orca_core.hand_config import OrcaHandConfig
from orca_core.legacy_control import LegacyLimits
from orca_core.vision.demonstration import load_store, save_store, store_path, build_demo_mappings
from orca_core.vision.pose_learning import METHOD
from orca_core.vision.tracking import load_settings
from orca_core.vision.upstream import create_tracker


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--settings', type=Path, default=ROOT / 'vision_teleop.json')
    parser.add_argument('--config', default=str(ROOT / 'configs/sts3215-right/config.yaml'))
    parser.add_argument('--apply', action='store_true')
    args = parser.parse_args()
    tracker = create_tracker(load_settings(args.settings), args.settings)
    hand = SimpleNamespace(config=OrcaHandConfig.from_config_path(args.config))
    data = load_store(args.settings)
    data['method'] = METHOD
    maps, skipped = build_demo_mappings(hand, tracker.settings, args.settings,
                                       LegacyLimits(hand, args.settings), data)
    if not maps:
        raise ValueError(f'No joints available for learning: {skipped}')
    report = next(iter(maps.values())).model.report(data['poses'])
    report['skipped'] = skipped
    if args.apply:
        from orca_core.vision.collision import readiness
        if readiness(args.settings) is not None:
            raise ValueError('Demonstration learning and measured collision-angle mapping cannot be enabled together')
        data['enabled'] = True
        # Keep the original store intact as a one-time backup; no serial access.
        backup = store_path(args.settings).with_suffix('.before_learning.json')
        if not backup.exists():
            backup.write_bytes(store_path(args.settings).read_bytes())
        save_store(args.settings, data)
    report['source_sha256'] = hashlib.sha256(store_path(args.settings).read_bytes()).hexdigest()
    report_path = args.settings.with_name('vision_demonstration_learning_report.json')
    write_json_atomic(report_path, report)
    print(json.dumps(report, ensure_ascii=False, indent=2))
    print(f'Report: {report_path}; selected for follow: {args.apply}. No hardware commands sent.')


if __name__ == '__main__':
    main()
