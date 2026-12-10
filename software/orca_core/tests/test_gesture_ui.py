"""Camera-only UI lifecycle checks, with no camera or motor connection."""
from types import SimpleNamespace
import tkinter as tk
from tkinter import ttk

import pytest

from orca_core.vision import gesture_ui
from orca_core.vision.gestures import GestureMatch, FEATURE_COUNT, load_samples
from orca_core.vision.tracking import Frame


@pytest.fixture(scope='module')
def gui_root():
    # One interpreter, as in the desktop app. Recreate pages between tests.
    root = tk.Tk()
    root.withdraw()
    yield root
    root.destroy()


@pytest.fixture
def page(tmp_path, gui_root):
    notebook = ttk.Notebook(gui_root)
    # Deliberately no hand_provider or motor APIs: learning works offline.
    owner = SimpleNamespace(px=lambda n: n, notebook=notebook,
                            settings_path=tmp_path / 'vision_teleop.json',
                            tracker=SimpleNamespace(settings={'frame_timeout_s': .5, 'min_confidence': .8}))
    view = gesture_ui.GesturePage(notebook, owner)
    notebook.add(view, text='Learning')
    yield view
    notebook.destroy()


def frame(sequence, timestamp):
    return Frame(sequence, timestamp, None, None, 'Right', .99, 'test',
                 tuple((i / 20, i / 20, 0) for i in range(21)),
                 tuple((i / 20, i / 20) for i in range(21)))


def test_only_unique_frames_stabilize_and_stale_or_lost_clear(page, monkeypatch):
    now = [100.0]
    monkeypatch.setattr(gesture_ui, 'monotonic', lambda: now[0])
    monkeypatch.setattr(gesture_ui, 'classify', lambda *a: GestureMatch('Rock', .95, 'rule'))
    first = frame(1, now[0])
    page.tick(first)
    now[0] += .3
    for _ in range(5):
        page.tick(first)
    assert page.match is None
    for i in range(2, 6):
        now[0] += .1
        page.tick(frame(i, now[0]))
    assert page.match.label == 'Rock'
    last = frame(5, now[0])
    now[0] += 1
    page.tick(last)
    assert page.match is None
    assert 'Unknown' in page.result.get()
    page.tick(None)
    assert page.match is None


def test_capture_persists_custom_label_without_hardware_and_delete(page, monkeypatch):
    sample = {'name': 'My pose', 'side': 'Right', 'features': [0.5] * FEATURE_COUNT}
    monkeypatch.setattr(gesture_ui, 'GestureSampler', lambda *a: SimpleNamespace(add=lambda *a: sample))
    page.name.set('My pose')
    page.capture()
    page.tick(None)
    assert page.sampler is None
    saved = load_samples(page.owner.settings_path)
    assert len(saved) == 1 and saved[0]['name'] == 'My pose'
    page.records.selection_set('0')
    page.delete()
    assert load_samples(page.owner.settings_path) == []


def test_corrupt_store_cannot_be_overwritten_by_learning(page):
    from orca_core.vision.gestures import store_path
    path = store_path(page.owner.settings_path)
    path.write_text('broken', encoding='utf-8')
    page.reload_samples()
    page.capture()
    assert page.load_error and page.sampler is None
    assert path.read_text(encoding='utf-8') == 'broken'


def test_pause_cancels_capture_and_clears_overlay(page):
    page.name.set('Paper')
    page.capture()
    assert page.sampler is not None
    page.canvas.create_text(0, 0, text='Paper', tags='gesture')
    page.pause()
    assert page.sampler is None and page.match is None
    assert not page.canvas.find_withtag('gesture')


def test_overlay_uses_letterbox_coordinates_and_replaces_old_label(page):
    canvas = page.canvas
    current = frame(1, 1)
    gesture_ui.draw_gesture(canvas, current, GestureMatch('Scissors', .9, 'rule'), (320, 240))
    assert any(canvas.itemcget(i, 'text') == 'Scissors' for i in canvas.find_withtag('gesture')
               if canvas.type(i) == 'text')
    gesture_ui.draw_gesture(canvas, current, None, (320, 240))
    texts = [canvas.itemcget(i, 'text') for i in canvas.find_withtag('gesture') if canvas.type(i) == 'text']
    assert texts == ['Unknown']


def test_tracking_page_shows_camera_without_gesture_labels(tmp_path, gui_root):
    from unittest.mock import Mock
    import numpy as np
    from orca_core.vision.ui import VisionPage
    root = gui_root
    tracker = SimpleNamespace(settings={'frame_timeout_s': .5, 'min_confidence': .8, 'joint_mapping': {}},
                              running=False, snapshot=lambda: (None, 'idle'), stop=Mock(), start=Mock())
    view = VisionPage(root, tmp_path / 'vision.json', lambda: ('disconnected', '', None), lambda n: n,
                      tracker=tracker)
    try:
        assert view.follower is None
        assert len(view.notebook.tabs()) == 3
        assert view.notebook.tab(view.calibration_check, 'text') == 'Calibration check'
        assert not view.joint_diagnostics.winfo_manager()
        view.diagnostic_button.invoke()
        assert view.joint_diagnostics.winfo_manager() == 'pack'
        view.diagnostic_button.invoke()
        assert not view.joint_diagnostics.winfo_manager()
        assert not hasattr(view, 'gesture_page')
        from orca_core.utils.timing import monotonic
        current = Frame(1, monotonic(), np.zeros((16, 16, 3), dtype=np.uint8), None, 'Right', .99, 'calibrating',
                        tuple([(0., 0., 0.)] * 21), tuple([(.5, .5)] * 21), 'Victory', .95)
        tracker.snapshot = lambda: (current, 'calibrating')
        view.after_cancel(view._after)
        view.refresh()
        assert view._image is not None
        assert not hasattr(view, 'gesture_status')
        assert not view.canvas.find_withtag('gesture')
        assert '99%' in view.camera_status.get()
        view.notebook.select(view.demonstration_page)
        root.update()
        view.notebook.select(view.follow_tab)
        root.update()
        assert view.follower is None
        tracker.start.assert_not_called()
    finally:
        view.close()
        view.destroy()


def test_follow_arm_clears_old_error_and_waits_for_a_valid_frame(tmp_path, gui_root):
    from unittest.mock import Mock
    from orca_core.vision.ui import VisionPage
    from orca_core.utils.timing import monotonic
    tracker = SimpleNamespace(settings={'frame_timeout_s': .5, 'min_confidence': .8, 'joint_mapping': {}},
                              running=False, snapshot=lambda: (None, 'idle'), stop=Mock(), start=Mock())
    view = VisionPage(gui_root, tmp_path / 'vision.json', lambda: ('connected', '', object()),
                      lambda n: n, tracker=tracker)
    view.refresh_mappings = lambda: setattr(view, '_mapping_ready', True)
    def refresh():
        view.after_cancel(view._after)
        view.refresh()
    try:
        gui_root.update()
        view._action_error = 'Review the hardware settings and check the arming confirmation'
        view.arm_button.invoke()
        refresh()
        assert view._auto_requested
        assert view._action_error is None
        assert 'Waiting' in view.arming_status.get()
        assert view.arm_button.cget('text') == 'Stop following'
        assert not view.arm_button.instate(['disabled'])
        assert view.follower is None
        view.arm_button.invoke()
        refresh()
        assert not view._auto_requested
        assert not view.arm_button.instate(['disabled'])
    finally:
        view.close()
        view.destroy()
