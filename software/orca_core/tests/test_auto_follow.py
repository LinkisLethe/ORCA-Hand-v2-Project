from types import SimpleNamespace
from unittest.mock import Mock

from tests.test_gesture_ui import gui_root
from orca_core.vision.ui import VisionPage
from orca_core.vision.tracking import Frame


def test_auto_waits_recovers_and_manual_stop_cancels(tmp_path, gui_root):
    tracker = SimpleNamespace(settings={'auto_follow': True, 'frame_timeout_s': .5,
                              'min_confidence': .7, 'joint_mapping': {}},
                              running=True, snapshot=lambda: (None, 'idle'), stop=Mock())
    view = VisionPage(gui_root, tmp_path / 'vision.json', lambda: ('connected', '', object()),
                      lambda n: n, tracker=tracker)
    view._mapping_ready = True
    view._start_follow = Mock()
    try:
        view.on_show()
        view._auto_tick(None, 10)
        assert view._auto_requested and not view._start_follow.called
        fresh = lambda t: Frame(int(t * 100), t, None, {'index_mcp': 20}, 'Right', .95, '')
        view._auto_tick(fresh(10), 10)
        view._auto_tick(fresh(10.2), 10.2)
        assert view._start_follow.call_count == 1
        view._auto_tick(None, 11)
        view._auto_tick(fresh(12), 12)
        view._auto_tick(fresh(12.2), 12.2)
        assert view._start_follow.call_count == 2
        view.stop_follow()
        view.pause()
        view.on_show()
        view._auto_tick(fresh(14), 14)
        view._auto_tick(fresh(15), 15)
        assert view._start_follow.call_count == 2
        assert not view._auto_requested
        view.arm()  # one click, even with no visible hand, enables waiting
        assert view._auto_requested
        view.follower = SimpleNamespace(fault='motor direction failure', stop=Mock(), close=Mock())
        view._auto_tick(fresh(16), 16)
        assert view._auto_requested  # mode stays on; hardware motion stays paused
        assert 'motor direction failure' in view.follow_status.get()
        assert view._start_follow.call_count == 2
        view._suspend_follow()
        assert view._auto_requested
        view.stop_follow()
        assert not view._auto_requested
    finally:
        view.close()
        view.destroy()


def test_manual_switch_does_not_auto_enable_and_survives_page_pause(tmp_path, gui_root):
    tracker = SimpleNamespace(settings={'auto_follow': False, 'frame_timeout_s': .5,
                              'min_confidence': .7, 'joint_mapping': {}},
                              running=True, snapshot=lambda: (None, 'idle'), stop=Mock())
    view = VisionPage(gui_root, tmp_path / 'vision.json', lambda: ('connected', '', object()),
                      lambda n: n, tracker=tracker)
    view._mapping_ready = True
    view._start_follow = Mock()
    fresh = lambda t: Frame(int(t * 100), t, None, {'index_mcp': 20}, 'Right', .95, '')
    try:
        view.on_show()
        view._auto_tick(fresh(10), 10)
        view._auto_tick(fresh(11), 11)
        assert not view._auto_requested and not view._start_follow.called
        view.arm()
        view.pause()
        assert view._auto_requested and not view._page_enabled
        view._auto_tick(fresh(12), 12)
        assert not view._start_follow.called
        view.on_show()
        view._auto_tick(fresh(13), 13)
        view._auto_tick(fresh(13.2), 13.2)
        assert view._start_follow.call_count == 1
        view.stop_follow()
        view.on_show()
        view._auto_tick(fresh(14), 14)
        view._auto_tick(fresh(15), 15)
        assert not view._auto_requested and view._start_follow.call_count == 1
    finally:
        view.close()
        view.destroy()


def test_fault_button_does_not_claim_waiting_for_hand(tmp_path, gui_root):
    tracker = SimpleNamespace(settings={'auto_follow': False, 'frame_timeout_s': .5,
                              'min_confidence': .7, 'joint_mapping': {}},
                              running=True, snapshot=lambda: (None, 'idle'), stop=Mock())
    view = VisionPage(gui_root, tmp_path / 'vision.json', lambda: ('connected', '', object()),
                      lambda n: n, tracker=tracker)
    try:
        view.arm()
        view.follower = SimpleNamespace(fault='mapping failed', engaged=False,
            heartbeat=Mock(), control_snapshot=lambda: ('fault', {}), snapshot=lambda: 'mapping failed',
            stop=Mock(), close=Mock())
        view.after_cancel(view._after)
        view.refresh()
        assert 'Fault paused' in view.arm_button.cget('text')
        assert 'Waiting for a hand' not in view.arm_button.cget('text')
        assert 'mapping failed' in view.arming_status.get()
        assert view._auto_requested
        view.stop_follow()
        view.after_cancel(view._after)
        view.refresh()
        assert view.arm_button.cget('text') == 'Enable live following'
        assert str(view.arm_button.cget('state')) == 'normal'
        assert not view._auto_requested
    finally:
        view.close()
        view.destroy()


def test_fault_arriving_during_page_teardown_survives_worker_replacement(tmp_path, gui_root):
    tracker = SimpleNamespace(settings={'auto_follow': False, 'frame_timeout_s': .5,
                              'min_confidence': .7, 'joint_mapping': {}},
                              running=True, snapshot=lambda: (None, 'idle'), stop=Mock())
    view = VisionPage(gui_root, tmp_path / 'vision.json', lambda: ('connected', '', object()),
                      lambda n: n, tracker=tracker)
    try:
        view.arm()
        worker = SimpleNamespace(fault=None, stop=Mock())
        worker.close = lambda: setattr(worker, 'fault', 'motor direction failure')
        view.follower = worker
        view.release_hand()
        assert view.follower is None
        assert view._auto_requested
        view._start_follow = Mock()
        view.on_show()
        fresh = lambda t: Frame(int(t * 100), t, None, {'index_mcp': 20}, 'Right', .95, '')
        view._auto_tick(fresh(10), 10)
        view._auto_tick(fresh(11), 11)
        assert 'motor direction failure' in view.follow_status.get()
        assert not view._start_follow.called
    finally:
        view.close()
        view.destroy()
