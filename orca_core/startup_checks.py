"""Read-only diagnostics for the prerequisites of guarded STS motion."""
from pathlib import Path

from .hardware.motor_load_protection import LoadProtectionConfig
from .vision.tracking import load_settings


def check_motion_settings(path, motor_ids=None):
    rows = []
    path = Path(path)
    try:
        settings = load_settings(path)
        hardware = settings['hardware']
        if not isinstance(hardware, dict):
            raise ValueError('hardware 必须是保护参数对象')
        rows.append(('保护配置文件', True, str(path)))
    except Exception as exc:
        return [('保护配置文件', False, f'{path}\n{exc}')]
    rows.append(('实机参数确认', hardware.get('confirmed') is True,
                 'hardware.confirmed 必须在实际标定后确认；不能仅为消除提示而勾选。'))
    expected = set(motor_ids) if motor_ids is not None else None
    for field, name in (('position_limits_counts', '控制软限位'), ('load_protection', '电流与堵转保护')):
        try:
            entries = {int(mid): values for mid, values in hardware[field].items()}
            if not entries:
                raise ValueError('尚未填写任何电机参数')
            for mid, values in entries.items():
                if field == 'position_limits_counts':
                    low, high = values
                    if type(low) is not int or type(high) is not int or not 0 <= low < high <= 4095:
                        raise ValueError(f'电机 {mid}：需要 0..4095 内不跨零且留有余量的整数区间')
                else:
                    LoadProtectionConfig(**values)
            if expected is None:
                raise ValueError('参数格式有效；尚未连接，无法核对是否覆盖全部电机')
            if set(entries) != expected:
                raise ValueError(f'缺少电机 {sorted(expected - set(entries))}；多余电机 {sorted(set(entries) - expected)}')
            rows.append((name, True, f'已覆盖全部 {len(expected)} 个电机；实测正确性仍需核对。'))
        except Exception as exc:
            rows.append((name, False, str(exc)))
    for field, name, high in (('torque_limit_raw', '扭矩上限', 1000),
                              ('position_speed_counts_s', '电机速度上限', 32766)):
        value = hardware.get(field)
        rows.append((name, type(value) is int and 1 <= value <= high,
                     f'{field} = {value}；需为 1..{high} 内经实机验证的整数。'))
    if settings.get('tracker_backend') == 'upstream':
        try:
            from .vision.upstream import UpstreamTracker
            tracker = UpstreamTracker(settings, path.with_name('upstream_teleop.json'))
            executable = tracker.python_path()
            urdf = tracker.config_path.parent / tracker.config['models']['Right']['urdf']
            if not urdf.is_file():
                raise FileNotFoundError(f'缺少右手模型：{urdf}')
            rows.append(('独立视觉环境路径', True,
                         f'{executable}\n右手模型已找到；启动识别时检查包版本和模型加载。'))
        except Exception as exc:
            rows.append(('独立视觉环境路径', False, str(exc)))
    return rows
