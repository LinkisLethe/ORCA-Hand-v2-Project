"""Check shared desktop parameters without connecting motors or opening a camera."""
import argparse
import json
from pathlib import Path
import subprocess
import sys
from types import SimpleNamespace

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from orca_core.hand_config import OrcaHandConfig
from orca_core.legacy_control import LegacyLimits
from orca_core.motor_poses import read_poses
from orca_core.motion_speed import valid_motor_speed
from orca_core.rps_motion import load_game_poses
from orca_core.vision.legacy_follow import build_mappings, FollowPositionLimits
from orca_core.vision.tracking import load_settings
from orca_core.vision.upstream import UpstreamTracker, FINGER_JOINTS


# These files preserve the shipped hand's behavior, even where the runtime
# tolerates their absence by falling back to generic defaults.
REQUIRED = (
    'servo_debug.json', 'servo_limits.json', 'servo_records.txt', 'motion_speed.json',
    'vision_teleop.json', 'vision_legacy_mapping.json', 'upstream_teleop.json',
    'vision_collision.json', 'vision_demonstrations.json', 'vision_axis_calibration.json',
    'configs/sts3215-right/config.yaml',
    'configs/sts3215-right/commissioning_limits.json',
    'configs/sts3215-right/manual_directions.json',
    'configs/sts3215-right/motor_poses.json',
    'configs/sts3215-right/follow_reference_poses.json',
    'configs/sts3215-right/vision_angle_samples.json',
    'configs/sts3215-right/servo_records.txt',
    'environment.yml', 'pyproject.toml', 'requirements-upstream.txt',
    'start_orca.bat', 'start_orca.pyw', '.gitignore', 'README.md',
    'scripts/configure_environment.py', 'scripts/check_checkout.py',
    'scripts/setup_upstream_teleop.py', 'scripts/upstream_teleop_worker.py',
    'scripts/setup_gesture_model.py', 'scripts/setup_collision_models.py',
    'scripts/check_collision_models.py', 'scripts/audit_v1000_joint_axes.py',
    'scripts/setup_live_view.py', 'docs/vision.md',
    'docs/code-guide.md', 'docs/desktop-guide.md',
)

MACHINE_LOCAL = ('orca_environment.local.json', 'motion_speed.local.json')


def check_files(root):
    missing = [name for name in REQUIRED if not (root / name).is_file()]
    if missing:
        raise ValueError('Missing shared files:\n  ' + '\n  '.join(missing))
    for name in REQUIRED:
        if Path(name).suffix == '.json':
            json.loads((root / name).read_text(encoding='utf-8'))


def check_git(root):
    """Check the index and pending changes; no fetch, staging or commits."""
    def git(*args):
        return subprocess.check_output(['git', '-C', str(root), *args], encoding='utf-8')

    tracked = set(git('ls-files', '-z', '--', '.').split('\0'))
    local_files = sorted(set(MACHINE_LOCAL) & tracked)
    if local_files:
        raise ValueError('Machine-specific files must not be tracked by Git; '
                         'use git rm --cached to keep local copies:\n  '
                         + '\n  '.join(local_files))
    candidates = set(REQUIRED)
    for directory in ('orca_core', 'scripts', 'tests', 'configs'):
        candidates.update(p.relative_to(root).as_posix() for p in (root / directory).rglob('*')
                          if p.is_file() and p.suffix in ('.py', '.json', '.yaml', '.yml')
                          and '__pycache__' not in p.parts)
    # Include newly saved root-level calibration/gesture records too.
    candidates.update(p.name for p in root.glob('*.json') if not p.name.endswith('.local.json'))
    missing = sorted(candidates - tracked)
    pending = git('diff', 'HEAD', '--name-only', '--', '.').splitlines()
    if pending:
        print('Uncommitted changes (not in the current commit):\n  ' + '\n  '.join(pending))
    if missing:
        raise ValueError('Files not tracked by Git (untracked or ignored):\n  ' + '\n  '.join(missing))
    if pending:
        raise ValueError('Commit the reviewed changes before publishing this version.')
    print('Git file coverage OK; no pending tracked changes. Remote upload is not checked.')


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--git', action='store_true', help='Require shared files to be tracked and committed')
    args = parser.parse_args(argv)
    check_files(ROOT)
    hand = SimpleNamespace(config=OrcaHandConfig.from_config_path(
        str(ROOT / 'configs/sts3215-right/config.yaml')))
    limits = LegacyLimits(hand, ROOT / 'vision_teleop.json')
    ready = sum(limits.ready(mid) for mid in hand.config.motor_ids)
    poses = read_poses(hand)
    speed = json.loads((ROOT / 'motion_speed.json').read_text(encoding='utf-8')).get('speed_counts_s')
    if not valid_motor_speed(speed):
        raise ValueError('Invalid shared motion_speed.json')
    settings_path = ROOT / 'vision_teleop.json'
    settings = load_settings(settings_path)
    if settings.get('tracker_backend') == 'upstream':
        # Construction only validates the model-angle configuration; never start
        # the tracker or inspect this computer's environment override.
        settings = UpstreamTracker(settings, ROOT / 'upstream_teleop.json').settings
    mapped_limits, mappings, skipped = build_mappings(hand, settings, settings_path)
    FollowPositionLimits(mapped_limits, settings, mappings)
    if skipped or set(mappings) != FINGER_JOINTS:
        raise ValueError(f'Incomplete saved visual mappings: {skipped}; missing={sorted(FINGER_JOINTS - set(mappings))}')
    game_poses = load_game_poses(hand, settings_path)
    print(f'Configuration loaded: {len(hand.config.motor_ids)} motors, {ready} with confirmed limits')
    print('Saved poses: ' + ', '.join(item['name'] for item in poses['poses'].values()))
    print(f'Shared speed: {speed} counts/s; visual mappings: {len(mappings)}; RPS poses: {len(game_poses)}')
    print('Shared configuration OK. No hardware connection or camera opened.')
    print('Downloaded vision assets/environment are NOT checked; follow the --check command in docs/vision.md.')
    if args.git:
        check_git(ROOT)


if __name__ == '__main__':
    try:
        main()
    except (ValueError, OSError, subprocess.CalledProcessError) as exc:
        raise SystemExit(str(exc)) from exc
