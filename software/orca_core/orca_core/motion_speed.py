"""Shared local speed for continuous desktop motion commands."""
import json
from pathlib import Path

from .commissioning import write_json_atomic
from .legacy_motion import MAX_MOTOR_SPEED


DEFAULT_ACTION_SPEED = 180
MIN_MOTOR_SPEED = 30


def _speed_path(settings_path):
    return Path(settings_path).with_name('motion_speed.local.json')


def valid_motor_speed(speed):
    return type(speed) is int and MIN_MOTOR_SPEED <= speed <= MAX_MOTOR_SPEED


def load_action_speed(settings_path):
    local = _speed_path(settings_path)
    for path in (local, local.with_name('motion_speed.json')):
        try:
            data = json.loads(path.read_text(encoding='utf-8'))
            break
        except FileNotFoundError:
            continue
    else:
        return DEFAULT_ACTION_SPEED
    if not isinstance(data, dict):
        raise ValueError('Invalid local motion speed settings.')
    if 'speed_counts_s' in data:
        speed = data['speed_counts_s']
        if valid_motor_speed(speed):
            return speed
    else:
        # Translate an existing multiplier against the former common base.
        percent = data.get('percent')
        if type(percent) is int and 50 <= percent <= 200:
            return round(DEFAULT_ACTION_SPEED * percent / 100)
    raise ValueError('Action speed must be an integer in 30..32767 counts/s')


def save_action_speed(settings_path, speed):
    if not valid_motor_speed(speed):
        raise ValueError('Action speed must be an integer in 30..32767 counts/s')
    write_json_atomic(_speed_path(settings_path), {'speed_counts_s': speed})


def target_brake_distance(speed):
    # Keep the existing 35-count approach, with half a second for extra speed.
    return 35 + max(0, speed - 300) * 0.5
