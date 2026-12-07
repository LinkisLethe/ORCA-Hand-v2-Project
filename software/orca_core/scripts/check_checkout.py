"""Check shared desktop parameters without connecting motors or opening a camera."""
import json
from pathlib import Path
import sys
from types import SimpleNamespace

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from orca_core.hand_config import OrcaHandConfig
from orca_core.legacy_control import LegacyLimits
from orca_core.motor_poses import read_poses


def main():
    # These are runtime inputs, not disposable caches or machine-local settings.
    required = (
        'servo_debug.json', 'servo_limits.json', 'servo_records.txt',
        'vision_teleop.json', 'vision_legacy_mapping.json', 'upstream_teleop.json',
        'vision_collision.json', 'configs/sts3215-right/config.yaml',
        'configs/sts3215-right/commissioning_limits.json',
        'configs/sts3215-right/manual_directions.json',
        'configs/sts3215-right/motor_poses.json',
    )
    for name in required:
        path = ROOT / name
        if not path.is_file():
            raise SystemExit(f'Missing shared configuration: {name}')
        if path.suffix == '.json':
            json.loads(path.read_text(encoding='utf-8'))
    hand = SimpleNamespace(config=OrcaHandConfig.from_config_path(
        str(ROOT / 'configs/sts3215-right/config.yaml')))
    limits = LegacyLimits(hand, ROOT / 'vision_teleop.json')
    ready = sum(limits.ready(mid) for mid in hand.config.motor_ids)
    poses = read_poses(hand)
    print(f'Configuration loaded: {len(hand.config.motor_ids)} motors, {ready} with confirmed limits')
    print('Saved poses: ' + ', '.join(item['name'] for item in poses['poses'].values()))
    print('Desktop files OK. No hardware connection or camera opened.')
    print('For optional downloaded vision assets, follow docs/vision.md.')


if __name__ == '__main__':
    main()
