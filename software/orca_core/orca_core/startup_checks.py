"""Read-only diagnostics for the prerequisites of guarded STS motion."""
from pathlib import Path

from .hardware.motor_load_protection import LoadProtectionConfig
from .vision.tracking import load_settings


def check_motion_settings(path, motor_ids=None, *, include_tracking=True):
    rows = []
    path = Path(path)
    try:
        settings = load_settings(path)
        hardware = settings['hardware']
        if not isinstance(hardware, dict):
            raise ValueError('hardware must be a protection settings object')
        rows.append(('Protection settings', True, str(path)))
    except Exception as exc:
        return [('Protection settings', False, f'{path}\n{exc}')]
    rows.append(('Hardware confirmation', hardware.get('confirmed') is True,
                 'Set hardware.confirmed only after physical calibration and verification.'))
    imported = hardware.get('legacy_limit_import')
    if imported is not None:
        valid = isinstance(imported, dict)
        rows.append(('Legacy limit coordinates', valid and imported.get('coordinates_confirmed') is True,
                     (f"Imported motors {imported.get('motor_ids', [])} with {imported.get('margin_counts')} counts of clearance. "
                      'Verify travel direction, zero reference and clearance; then confirm legacy_limit_import.coordinates_confirmed.')
                     if valid else 'Invalid legacy limit import metadata'))
    expected = set(motor_ids) if motor_ids is not None else None
    for field, name in (('position_limits_counts', 'Position soft limits'), ('load_protection', 'Current and stall protection')):
        try:
            entries = {int(mid): values for mid, values in hardware[field].items()}
            if not entries:
                raise ValueError('No motor parameters configured')
            for mid, values in entries.items():
                if field == 'position_limits_counts':
                    low, high = values
                    if type(low) is not int or type(high) is not int or not 0 <= low < high <= 4095:
                        raise ValueError(f'Motor {mid}: expected an integer interval within 0..4095, with clearance and no wrapping')
                else:
                    LoadProtectionConfig(**values)
            if expected is None:
                raise ValueError('Valid format; connect to verify coverage of every motor')
            if set(entries) != expected:
                raise ValueError(f'Missing motors {sorted(expected - set(entries))}; extra motors {sorted(set(entries) - expected)}')
            rows.append((name, True, f'Covers all {len(expected)} motors; physical measurements still require verification.'))
        except Exception as exc:
            rows.append((name, False, str(exc)))
    for field, name, high in (('torque_limit_raw', 'Torque cap', 1000),
                              ('position_speed_counts_s', 'Motor speed cap', 32766)):
        value = hardware.get(field)
        rows.append((name, type(value) is int and 1 <= value <= high,
                     f'{field} = {value}; must be a verified integer in 1..{high}.'))
    if include_tracking and settings.get('tracker_backend') == 'upstream':
        try:
            from .vision.upstream import UpstreamTracker
            tracker = UpstreamTracker(settings, path.with_name('upstream_teleop.json'))
            executable = tracker.python_path()
            urdf = tracker.config_path.parent / tracker.config['models']['Right']['urdf']
            if not urdf.is_file():
                raise FileNotFoundError(f'Right-hand model missing: {urdf}')
            rows.append(('Tracking environment', True,
                         f'{executable}\nRight-hand model found. Package versions and model loading are checked at startup.'))
        except Exception as exc:
            rows.append(('Tracking environment', False, str(exc)))
    return rows
