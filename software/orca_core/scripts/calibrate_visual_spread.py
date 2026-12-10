"""Preview or apply spread directions from two operator-paired poses; no hardware I/O."""
import argparse
import json
from pathlib import Path
import sys
from types import SimpleNamespace

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from orca_core.commissioning import write_json_atomic
from orca_core.hand_config import OrcaHandConfig
from orca_core.vision.demonstration import spread_overrides_from_poses
from orca_core.vision.legacy_follow import mapping_path
from orca_core.vision.tracking import load_settings
from orca_core.vision.upstream import create_tracker


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--poses', nargs=2, default=['Fingers together', 'Fingers spread'])
    parser.add_argument('--settings', type=Path, default=ROOT / 'vision_teleop.json')
    parser.add_argument('--config', default=str(ROOT / 'configs/sts3215-right/config.yaml'))
    parser.add_argument('--apply', action='store_true')
    args = parser.parse_args()
    tracker = create_tracker(load_settings(args.settings), args.settings)
    hand = SimpleNamespace(config=OrcaHandConfig.from_config_path(args.config))
    overrides = spread_overrides_from_poses(hand, tracker.settings, args.settings, args.poses)
    print(json.dumps(overrides, ensure_ascii=False, indent=2))
    if args.apply:
        path = mapping_path(args.settings)
        data = json.loads(path.read_text(encoding='utf-8')) if path.exists() else {}
        data.update(overrides)
        write_json_atomic(path, data)
        print(f'Saved: {path}. Reload settings; use endpoint mapping to follow.')


if __name__ == '__main__':
    main()
