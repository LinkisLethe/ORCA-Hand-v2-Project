"""GUI liveness and single-owner arming regression checks without hardware."""
import threading
import time
from types import SimpleNamespace

import pytest

from orca_core.utils.timing import monotonic
from orca_core.vision.follow import FollowWorker
from tests.test_vision import hand, settings, frame


def wait_until(predicate, timeout=2):
    deadline = monotonic() + timeout
    while monotonic() < deadline:
        if predicate():
            return
        time.sleep(0.005)
    assert predicate()


def fresh_tracker():
    sequence = 0
    def snapshot():
        nonlocal sequence
        sequence += 1
        return frame(sequence=sequence), 'live'
    return SimpleNamespace(snapshot=snapshot)


def test_gui_freeze_stops_even_while_camera_stays_fresh(hand, settings):
    worker = FollowWorker(fresh_tracker(), settings, ui_timeout_s=0.18)
    try:
        worker.arm(hand)
        wait_until(lambda: worker.bridge.active)
        wait_until(lambda: not worker.engaged)
        assert 'UI heartbeat timeout' in worker.snapshot()
        assert not hand.motor_client._torque_enabled[2]
        sent = len(hand.commands)
        worker.heartbeat()
        time.sleep(0.1)
        assert len(hand.commands) == sent
        assert hand.events.count('enable') == 1
    finally:
        worker.close()


def test_non_gui_worker_does_not_require_heartbeat(hand, settings):
    worker = FollowWorker(fresh_tracker(), settings)
    try:
        worker.arm(hand)
        wait_until(lambda: worker.bridge.active)
        time.sleep(0.4)
        assert worker.bridge.active
        assert hand.motor_client._torque_enabled[2]
    finally:
        worker.close()


def test_gui_lease_expiring_during_arm_never_enables_torque(hand, settings):
    entered, release = threading.Event(), threading.Event()
    original = hand.set_control_mode
    def blocked_mode(mode, ids):
        entered.set()
        assert release.wait(2)
        original(mode, ids)
    hand.set_control_mode = blocked_mode
    worker = FollowWorker(fresh_tracker(), settings, ui_timeout_s=0.12)
    try:
        worker.arm(hand)
        assert entered.wait(1)
        time.sleep(0.14)
        release.set()
        wait_until(lambda: not worker.engaged)
        assert 'UI heartbeat timeout' in worker.snapshot()
        assert 'enable' not in hand.events
    finally:
        release.set()
        worker.close()


def test_arming_remains_engaged_after_request_dequeued(hand, settings):
    entered, release = threading.Event(), threading.Event()
    original = hand.get_joint_position
    def blocked_position():
        entered.set()
        assert release.wait(2)
        return original()
    hand.get_joint_position = blocked_position
    worker = FollowWorker(fresh_tracker(), settings)
    try:
        worker.arm(hand)
        assert entered.wait(1)
        assert worker._requests.empty()
        assert worker.bridge.hand is None
        assert worker.engaged
        with pytest.raises(ValueError, match='starting'):
            worker.arm(hand)
        worker.stop()
        release.set()
        wait_until(lambda: not worker.engaged)
        assert 'enable' not in hand.events
    finally:
        release.set()
        worker.close()
