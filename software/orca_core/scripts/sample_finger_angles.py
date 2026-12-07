"""Interactive single-joint sampling. No connection unless --connect is supplied.

Commands: select JOINT | jog + | jog - | capture | record TOKEN DEGREES |
          samples | export | release | quit
No automatic poses, no group motion, no limit editing. Close/disconnect other
serial-port owners before starting. Angles are stored as user estimates.
"""
import argparse
import json
from pathlib import Path
import queue
import sys
import threading

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--connect', action='store_true', help='Connect only; no motion until an explicit jog command')
    parser.add_argument('--restore-pose', help='Explicitly restore this saved pose before starting single-joint sampling')
    parser.add_argument('--config', type=Path, default=ROOT / 'configs/sts3215-right/config.yaml')
    parser.add_argument('--settings', type=Path, default=ROOT / 'vision_teleop.json')
    args = parser.parse_args()
    if not args.connect:
        print(__doc__)
        print('Preview only: no serial port opened. Add --connect for a supervised session.')
        return
    from orca_core import load_hand
    from orca_core.vision.angle_sampling import AngleSamplingSession
    hand = load_hand(config_path=str(args.config), engage_feedback=False, engage_sensors=False)
    session = None
    commands = queue.Queue()
    def read_commands():
        for line in sys.stdin:
            commands.put(line.strip())
        commands.put('quit')
    def emit(value):
        print(json.dumps(value, ensure_ascii=False, allow_nan=False), flush=True)
    try:
        ok, message = hand.connect(interactive=False)
        if not ok:
            raise RuntimeError(message)
        if args.restore_pose:
            from orca_core.motor_poses import read_poses
            from orca_core.connect_recovery import recover_on_connect
            matches = [key for key, pose in read_poses(hand)['poses'].items()
                       if pose['name'] == args.restore_pose]
            if len(matches) != 1:
                raise ValueError('Saved pose name must match exactly one existing pose')
            message = recover_on_connect(hand, args.settings, threading.Event(),
                                         lambda text: emit(dict(status=text)), pose_id=matches[0])
            emit(dict(status=message))
        session = AngleSamplingSession(hand, args.settings)
        threading.Thread(target=read_commands, daemon=True).start()
        emit(dict(status='Connected / No motion', commands=__doc__))
        while True:
            try:
                line = commands.get(timeout=90)
            except queue.Empty:
                session.release()
                emit(dict(status='Idle timeout / selected motor released / capture invalidated'))
                continue
            parts = line.split()
            if not parts:
                continue
            try:
                if parts == ['quit']:
                    break
                elif len(parts) == 2 and parts[0] == 'select':
                    result = session.select(parts[1])
                elif len(parts) == 2 and parts[0] == 'jog' and parts[1] in ('+', '-'):
                    result = session.jog(1 if parts[1] == '+' else -1)
                elif parts == ['capture']:
                    result = session.capture()
                elif len(parts) == 3 and parts[0] == 'record':
                    result = session.record(parts[1], float(parts[2]))
                elif parts == ['samples']:
                    result = session.read_samples()
                elif parts == ['export']:
                    session.release()
                    result = session.export()
                elif parts == ['release']:
                    session.release()
                    result = dict(status='Selected motor released')
                else:
                    raise ValueError('Unknown command; see --help')
                emit(result)
            except Exception as exc:
                session.release()
                emit(dict(error=str(exc)))
    finally:
        try:
            if session is not None:
                session.close()
        finally:
            hand.disconnect()


if __name__ == '__main__':
    main()
