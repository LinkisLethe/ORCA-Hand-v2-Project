"""English display must preserve canonical motor and calibration values."""
import tkinter as tk
import re
import json
from tkinter import ttk
from pathlib import Path
from unittest.mock import Mock

import pytest

from orca_core.utils.ui_language import tr, display_var, DisplayCombobox
from orca_core.utils.tk_theme import apply_theme, show_pressed_arrow


@pytest.fixture
def english_root(monkeypatch):
    # A legacy language preference must not restore translated widgets.
    monkeypatch.setenv('ORCA_LANGUAGE', 'zh_CN')
    root = tk.Tk()
    root.withdraw()
    yield root
    try:
        root.destroy()
    except tk.TclError:
        pass  # LauncherWindow.close() already destroys its root.


def test_project_sources_and_documentation_use_english():
    root = Path(__file__).resolve().parents[1]
    files = [root / 'README.md', root / 'servo_limits.json', root / 'start_orca.pyw']
    for folder, pattern in (('orca_core', '*.py'), ('scripts', '*.py'), ('docs', '*.md')):
        files.extend((root / folder).rglob(pattern))
    non_english = [str(path.relative_to(root)) for path in files
                   if re.search(r'[\u3400-\u9fff]', path.read_text(encoding='utf-8'))]
    assert not non_english, non_english
    # JSON may hide translated names behind Unicode escape sequences.
    records = list(root.glob('*.json')) + list((root / 'configs').rglob('*.json'))
    for path in records:
        rendered = json.dumps(json.loads(path.read_text(encoding='utf-8')), ensure_ascii=False)
        assert not re.search(r'[\u3400-\u9fff]', rendered), path


def test_status_translation_preserves_source_and_tracks_updates(english_root):
    source = tk.StringVar(english_root, 'Connected / 17 motors')
    rendered = display_var(source)
    assert rendered.get() == 'Connected / 17 motors'
    assert source.get() == 'Connected / 17 motors'
    source.set('Moving: Inward')
    assert rendered.get() == 'Moving: Inward'
    assert source.get() == 'Moving: Inward'
    assert tr('Motor 2 / Index · Tip flexion') == 'Motor 2 / Index · Tip flexion'


def test_direction_choice_displays_english_and_preserves_saved_direction(english_root):
    source = tk.StringVar(english_root, 'Inward')
    combo = DisplayCombobox(english_root, textvariable=source,
                            values=['Inward', 'Outward'], state='readonly')
    assert combo.get() == 'Inward'
    assert source.get() == 'Inward'
    combo.current(1)
    assert source.get() == 'Outward'
    assert combo.get() == 'Outward'
    source.set('Inward')
    assert combo.get() == 'Inward'
    combo.configure(values=['Left', 'Right'])
    combo.current(0)
    assert source.get() == 'Left'
    combo.destroy()
    source.set('Outward')  # Destroyed editors must remove their variable traces.


def test_only_pressed_direction_darkens_and_release_clears_it(english_root):
    style = apply_theme(english_root, lambda value: value)
    minus = ttk.Button(english_root, style='Jog.TButton')
    plus = ttk.Button(english_root, style='Jog.TButton')
    show_pressed_arrow(minus, plus, 1)
    assert plus.instate(['pressed']) and minus.instate(['!pressed'])
    assert style.lookup('Jog.TButton', 'background', ('pressed',)) == '#064651'
    show_pressed_arrow(minus, plus, None)
    assert plus.instate(['!pressed']) and minus.instate(['!pressed'])


def test_english_desk_pages_and_selected_joint_remain_read_only(english_root):
    from orca_core.launcher import LauncherWindow, ConnectionController

    core = Path(__file__).resolve().parents[1]
    factory = Mock(side_effect=AssertionError('Display check must not access hardware'))
    window = LauncherWindow(english_root, core / 'servo_debug.json',
                            ConnectionController(factory), preload_vision=False, auto_connect=False)
    try:
        assert window.start_button['text'] == 'Connect device  →'
        assert window.nav_buttons['joints']['text'] == '02   Joints and poses'
        window.show_joints()
        page = window.joint_page
        assert page.labels['index_pip']['text'] == 'Index · Tip flexion'
        window.show_commissioning()
        assert window.commissioning_page.mark_button['text'] == 'Mark current limit'
        assert tuple(window.commissioning_page.direction_entry['values'])[:2] == ('Inward', 'Outward')
        window.show_joints()
        assert window.pose_page.save_button['text'] == 'Save current pose'
        assert window.controller.snapshot()[0] == 'disconnected'
        factory.assert_not_called()
    finally:
        window.close()
