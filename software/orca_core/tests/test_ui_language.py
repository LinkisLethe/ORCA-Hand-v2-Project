"""Chinese display must preserve canonical motor and calibration values."""
import tkinter as tk
from tkinter import ttk
from pathlib import Path
from unittest.mock import Mock

import pytest

from orca_core.utils.ui_language import tr, display_var, DisplayCombobox
from orca_core.utils.tk_theme import apply_theme, show_pressed_arrow


@pytest.fixture
def chinese_root(monkeypatch):
    monkeypatch.setenv('ORCA_LANGUAGE', 'zh_CN')
    root = tk.Tk()
    root.withdraw()
    yield root
    try:
        root.destroy()
    except tk.TclError:
        pass  # LauncherWindow.close() already destroys its root.


def test_status_translation_preserves_source_and_tracks_updates(chinese_root):
    source = tk.StringVar(chinese_root, 'Connected / 17 motors')
    rendered = display_var(source)
    assert rendered.get() == '已连接 / 17 个电机'
    assert source.get() == 'Connected / 17 motors'
    source.set('Moving: Inward')
    assert rendered.get() == '正在运动: 向内'
    assert source.get() == 'Moving: Inward'
    assert tr('Motor 2 / Index · Tip flexion') == '电机 2 / 食指 · 末端屈伸'


def test_direction_choice_displays_chinese_but_preserves_saved_direction(chinese_root):
    source = tk.StringVar(chinese_root, 'Inward')
    combo = DisplayCombobox(chinese_root, textvariable=source,
                            values=['Inward', 'Outward'], state='readonly')
    assert combo.get() == '向内'
    assert source.get() == 'Inward'
    combo.current(1)
    assert source.get() == 'Outward'
    assert combo.get() == '向外'
    source.set('Inward')
    assert combo.get() == '向内'
    combo.configure(values=['Left', 'Right'])
    combo.current(0)
    assert source.get() == 'Left'
    combo.destroy()
    source.set('Outward')  # Destroyed editors must remove their variable traces.


def test_only_pressed_direction_darkens_and_release_clears_it(chinese_root):
    style = apply_theme(chinese_root, lambda value: value)
    minus = ttk.Button(chinese_root, style='Jog.TButton')
    plus = ttk.Button(chinese_root, style='Jog.TButton')
    show_pressed_arrow(minus, plus, 1)
    assert plus.instate(['pressed']) and minus.instate(['!pressed'])
    assert style.lookup('Jog.TButton', 'background', ('pressed',)) == '#064651'
    show_pressed_arrow(minus, plus, None)
    assert plus.instate(['!pressed']) and minus.instate(['!pressed'])


def test_chinese_desk_pages_and_selected_joint_remain_read_only(chinese_root):
    from orca_core.launcher import LauncherWindow, ConnectionController
    from orca_core.utils.tk_theme import ACCENT

    core = Path(__file__).resolve().parents[1]
    factory = Mock(side_effect=AssertionError('Display check must not access hardware'))
    window = LauncherWindow(chinese_root, core / 'servo_debug.json',
                            ConnectionController(factory), preload_vision=False, auto_connect=False)
    try:
        assert window.start_button['text'] == '连接设备  →'
        assert window.nav_buttons['joints']['text'] == '02   关节控制'
        window.show_joints()
        page = window.joint_page
        assert page.buttons['index_pip']['text'] == '食指 · 末端屈伸'
        page.selections['index_pip'].set(True)
        page.update_limit_feedback({})
        assert page.buttons['index_pip']['selectcolor'] == ACCENT
        assert page.buttons['index_pip']['fg'] == 'white'
        page.selections['index_pip'].set(False)
        page.update_limit_feedback({})
        assert page.buttons['index_pip']['fg'] != 'white'
        window.show_commissioning()
        assert window.commissioning_page.mark_button['text'] == '标记当前端点'
        assert tuple(window.commissioning_page.direction_entry['values'])[:2] == ('向内', '向外')
        window.show_poses()
        assert window.pose_page.move_button['text'] == '执行所选姿态'
        assert window.controller.snapshot()[0] == 'disconnected'
        factory.assert_not_called()
    finally:
        window.close()
